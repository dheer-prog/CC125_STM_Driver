#include "Cc1125.hpp"
#include "Registers.hpp"
#include <cmath>
#include <cstring>
#include <limits>

namespace radio {
namespace {
constexpr uint8_t SRES=0x30, SCAL=0x33, SRX=0x34, STX=0x35, SIDLE=0x36;
constexpr uint8_t SPWD=0x39, SFRX=0x3A, SFTX=0x3B, SNOP=0x3D;
constexpr uint8_t Idle=1, RxError=17, TxError=22;
bool validDeadline(uint32_t value) { return value > 0 && value <= 0x7FFFFFFFu; }
bool registerAddress(uint16_t a) { return a <= 0x2E || (a >= 0x2F00 && a <= 0x2FD9); }
}

const char* errorName(Error error) {
    static constexpr const char* names[] = {"OK","Busy","InvalidArgument","NotConfigured",
        "WrongPart","SPI","Timeout","BufferTooSmall","NoPacket","CRC","MalformedPacket",
        "RxOverflow","TxUnderflow","InvalidRSSI","Unsupported","RecoveryFailed","ADC","InvalidTemperature"};
    const auto index = static_cast<size_t>(error);
    return index < sizeof(names)/sizeof(names[0]) ? names[index] : "Unknown";
}
int Cc1125::cacheIndex(uint16_t address) {
    if (address <= 0x2E) return address;
    if (address >= 0x2F00 && address <= 0x2F39) return 47 + address - 0x2F00;
    return -1;
}
void Cc1125::deselect() { port_.delayUs(1); port_.select(false); port_.delayUs(1); }
Error Cc1125::selectReady() {
    port_.select(true);
    // Entered only after confirmed IDLE. Analog SO cannot supply a reliable
    // digital ready indication; use write-only restoration through SI/SCLK.
    if(temperatureMode_) {port_.delayUs(10);return Error::Ok;}
    const uint32_t start = port_.millis();
    while (!port_.ready()) {
        if (uint32_t(port_.millis()-start) >= 20) { deselect(); return Error::Timeout; }
        port_.delayUs(10);
    }
    port_.delayUs(1);
    return Error::Ok;
}
Error Cc1125::transaction(uint16_t address, bool read, uint8_t* data, size_t length, bool fifo) {
    if (!data || !length || length > 128 || (!fifo && !registerAddress(address)))
        return Error::InvalidArgument;
    auto e = selectReady();
    if (e != Error::Ok) return e;
    uint8_t header[2]{}, response[2]{};
    const bool extended = !fifo && address >= 0x2F00;
    header[0] = uint8_t((fifo ? 0x3F : extended ? 0x2F : address) |
                       (read ? 0x80 : 0) | ((fifo || length > 1) ? 0x40 : 0));
    header[1] = uint8_t(address);
    if (!port_.transfer(header, response, extended ? 2 : 1, 20)) e = Error::Spi;
    // Byte transfers also provide >125 ns spacing for configuration writes.
    for (size_t i=0; e==Error::Ok && i<length; ++i) {
        uint8_t tx = read ? 0 : data[i], rx = 0;
        if (!port_.transfer(&tx, &rx, 1, 20)) e = Error::Spi;
        if (read) data[i] = rx;
        if (!fifo && !read) port_.delayUs(1);
    }
    deselect();
    return e;
}
Error Cc1125::command(uint8_t cmd) {
    auto e = selectReady();
    if (e != Error::Ok) return e;
    uint8_t status = 0;
    if (!port_.transfer(&cmd, &status, 1, 20)) e = Error::Spi;
    if (e == Error::Ok && cmd == SRES) {
        port_.delayUs(100);
        const auto start=port_.millis();
        while (!port_.ready()) {
            if (uint32_t(port_.millis()-start)>=20) { e=Error::Timeout; break; }
            port_.delayUs(10);
        }
    }
    deselect();
    return e;
}
Error Cc1125::commandWithoutReady(uint8_t cmd) {
    // In blind synchronous mode GPIO1 is the continuously toggling serial
    // clock, so SO cannot be used as the usual CHIP_RDYn indication.
    port_.select(true);
    port_.delayUs(10);
    uint8_t status = 0;
    const bool ok = port_.transfer(&cmd, &status, 1, 20);
    deselect();
    return ok ? Error::Ok : Error::Spi;
}
Error Cc1125::readRegister(uint16_t a, uint8_t& v) {
    if (state_ == State::Sleeping) return Error::Busy; // SPI would wake the chip
    return transaction(a,true,&v,1);
}
Error Cc1125::put(uint16_t a, uint8_t v, bool remember) {
    auto e = transaction(a,false,&v,1);
    const int index=cacheIndex(a);
    if (e==Error::Ok && remember && index>=0) { cache_[index]=v; cached_[index]=true; }
    return e;
}
Error Cc1125::modify(uint16_t a, uint8_t mask, uint8_t value) {
    uint8_t v=0;
    auto e=readRegister(a,v);
    return e==Error::Ok ? put(a,uint8_t((v & ~mask) | (value & mask))) : e;
}
Error Cc1125::configurationAllowed() const {
    if (state_==State::Uninitialized || state_==State::Fault) return Error::NotConfigured;
    if (state_!=State::Idle || packetPending_ || event_.kind!=EventKind::None) return Error::Busy;
    return Error::Ok;
}
Error Cc1125::operationAllowed() const {
    auto e=configurationAllowed();
    return e==Error::Ok && (!profileValid_ || !packetValid_) ? Error::NotConfigured : e;
}
Error Cc1125::writeRegister(uint16_t a,uint8_t v) {
    auto e=configurationAllowed();
    if (e!=Error::Ok) return e;
    if (!registerAddress(a)) return Error::InvalidArgument;
    profileValid_=packetValid_=serialMode_=false;
    return put(a,v,false);
}
Error Cc1125::strobe(uint8_t cmd) {
    auto e=configurationAllowed();
    if (e!=Error::Ok) return e;
    if (cmd<0x30 || cmd>0x3D) return Error::InvalidArgument;
    profileValid_=packetValid_=serialMode_=false;
    e=command(cmd);
    state_=State::Fault; // Hardware state now under diagnostic ownership
    return e;
}
Error Cc1125::waitIdle(uint32_t timeoutMs) {
    const auto start=port_.millis();
    do {
        uint8_t marc=0;
        auto e=readRegister(reg::MARCSTATE,marc);
        if (e!=Error::Ok) return e;
        marc &= 0x1F;
        if (marc==Idle) return Error::Ok;
        if (marc==RxError) return Error::RxOverflow;
        if (marc==TxError) return Error::TxUnderflow;
        port_.delayUs(100);
    } while (uint32_t(port_.millis()-start)<timeoutMs);
    return Error::Timeout;
}
Error Cc1125::forceIdle() {
    auto e=command(SIDLE);
    if (e!=Error::Ok) return e;
    // Error states require FIFO flush strobes, not merely a SIDLE.
    uint8_t marc=0;
    e=readRegister(reg::MARCSTATE,marc);
    if (e!=Error::Ok) return e;
    if ((marc&0x1F)==RxError) e=command(SFRX);
    if ((marc&0x1F)==TxError) e=command(SFTX);
    return e==Error::Ok ? waitIdle() : e;
}
Error Cc1125::flush() {
    auto e=forceIdle();
    if (e==Error::Ok) e=command(SFRX);
    if (e==Error::Ok) e=command(SFTX);
    return e;
}
Error Cc1125::begin() { return reset(); }
Error Cc1125::reset() {
    port_.select(false);
    if (port_.hasResetPin()) { port_.resetPin(true); port_.delayUs(1000); port_.resetPin(false); }
    port_.delayUs(1000);
    state_=State::Idle;
    profileValid_=packetValid_=packetPending_=faultRx_=serialMode_=false;
    event_={}; cached_.fill(false);
    auto e=command(SRES);
    if(e==Error::Ok) temperatureMode_=false;
    Identity id{};
    if (e==Error::Ok) e=readIdentity(id);
    if (e==Error::Ok && id.part!=0x58) e=Error::WrongPart;
    if (e==Error::Ok) e=waitIdle();
    if (e!=Error::Ok) state_=State::Fault;
    return e;
}
Error Cc1125::readIdentity(Identity& id) {
    auto e=readRegister(reg::PARTNUMBER,id.part);
    return e==Error::Ok ? readRegister(reg::PARTVERSION,id.revision) : e;
}
Error Cc1125::configFailure(Error e) {
    if(e!=Error::Ok) { profileValid_=packetValid_=false; state_=State::Fault; }
    return e;
}
Error Cc1125::applyProfile(const Profile& p) {
    auto e=configurationAllowed();
    if(e!=Error::Ok) return e;
    if(!p.registers || !p.count || p.oscillatorHz<32000000 || p.oscillatorHz>44000000 ||
       p.minFrequencyHz>p.maxFrequencyHz) return Error::InvalidArgument;
    for(size_t i=0;i<p.count;++i) if(cacheIndex(p.registers[i].address)<0) return Error::InvalidArgument;
    profileValid_=packetValid_=serialMode_=false;
    // Reset makes sparse SmartRF exports deterministic rather than inheriting an old profile.
    e=command(SRES);
    if(e==Error::Ok) e=waitIdle();
    cached_.fill(false);
    for(size_t i=0;e==Error::Ok && i<p.count;++i) e=put(p.registers[i].address,p.registers[i].value);
    // Snapshot omitted reset-valued configuration too: sparse exports and sleep recovery
    // must not depend on the caller retaining the profile or on non-retained registers.
    for(size_t i=0;e==Error::Ok && i<CacheSize;++i) {
        const uint16_t a=i<47?uint16_t(i):uint16_t(0x2F00+i-47);
        uint8_t v=0;e=readRegister(a,v);
        if(e==Error::Ok) {cache_[i]=v;cached_[i]=true;}
    }
    if(e!=Error::Ok) return configFailure(e);
    profile_=p;
    profile_.registers=nullptr; // Values are owned in cache, no caller lifetime requirement
    profile_.count=0;
    profileValid_=true;
    return Error::Ok;
}
Error Cc1125::configurePacket(const PacketConfig& c) {
    auto e=configurationAllowed();
    if(e!=Error::Ok) return e;
    if(!profileValid_) return Error::NotConfigured;
    uint8_t preambleCode=0;
    // Explicit whole-byte map: 1->2, 2->4, 3->5, 4->6, ...
    switch(c.preambleBytes) {
        case 1:preambleCode=2;break; case 2:preambleCode=4;break; case 3:preambleCode=5;break;
        case 4:preambleCode=6;break; case 5:preambleCode=7;break; case 6:preambleCode=8;break;
        case 7:preambleCode=9;break; case 8:preambleCode=10;break; case 12:preambleCode=11;break;
        case 24:preambleCode=12;break; case 30:preambleCode=13;break; default:return Error::InvalidArgument;
    }
    if(!c.maxPayload || c.maxPayload>MaxPayload || c.preamblePattern>3 || c.addressMode>3 ||
       c.syncBytes<2 || c.syncBytes>4 || uint8_t(c.crc)>2 || uint8_t(c.lengthMode)>1)
        return Error::InvalidArgument;
    packetValid_=false; serialMode_=false;
    const RegisterValue values[]{
        {reg::PREAMBLE_CFG1,uint8_t(preambleCode*4+c.preamblePattern)},
        {reg::SYNC3,uint8_t(c.syncWord>>24)},{reg::SYNC2,uint8_t(c.syncWord>>16)},
        {reg::SYNC1,uint8_t(c.syncWord>>8)},{reg::SYNC0,uint8_t(c.syncWord)},
        {reg::PKT_CFG1,uint8_t((c.whitening?0x40:0)|(c.addressMode<<4)|(uint8_t(c.crc)<<2)|1)},
        {reg::PKT_CFG0,uint8_t(c.lengthMode==LengthMode::Variable?0x20:0)},
        {reg::PKT_LEN,c.maxPayload},{reg::DEV_ADDR,c.address},
        {reg::RFEND_CFG1,0x0F},{reg::RFEND_CFG0,0x00}, // IDLE after one packet
        {reg::IOCFG2,0x06} // PKT_SYNC_RXTX; preserve GPIO0 TCXO control
    };
    for(const auto& v:values) if(e==Error::Ok) e=put(v.address,v.value);
    if(e==Error::Ok) e=modify(reg::SYNC_CFG0,0x1C,uint8_t((c.syncBytes==2?2:c.syncBytes==3?4:5)<<2));
    if(e==Error::Ok) e=modify(reg::PKT_CFG2,0x1F,0); // FIFO packet mode, CCA disabled
    if(e==Error::Ok) e=modify(reg::MDMCFG1,0x40,0x40);
    if(e==Error::Ok) e=modify(reg::MDMCFG0,0x40,0);
    if(e==Error::Ok) e=modify(reg::FIFO_CFG,0x80,0); // Keep bad CRC for explicit reporting
    if(e==Error::Ok) e=modify(reg::SETTLING_CFG,0x18,0); // Manual errata-safe calibration
    if(e!=Error::Ok) return configFailure(e);
    packet_=c; packetValid_=true;
    return Error::Ok;
}
Error Cc1125::configureSynchronousSerial() {
    auto e=configurationAllowed();
    if(e!=Error::Ok) return e;
    if(!profileValid_) return Error::NotConfigured;
    packetValid_=false; serialMode_=false;
    // CC1125 synchronous serial mode, blind receive: the MCU supplies the
    // FX.25 flags/tag and searches the received bitstream for the tag.
    if(e==Error::Ok) e=modify(reg::PKT_CFG2,0x03,0x01);
    if(e==Error::Ok) e=modify(reg::MDMCFG1,0x40,0x00); // FIFO_EN=0
    if(e==Error::Ok) e=modify(reg::MDMCFG0,0x40,0x00); // TRANSPARENT_MODE_EN=0
    if(e==Error::Ok) e=modify(reg::SYNC_CFG0,0x07,0x00); // blind mode
    if(e==Error::Ok) e=modify(reg::PREAMBLE_CFG1,0xFC,0x00); // preamble is software data
    if(e==Error::Ok) e=modify(reg::TOC_CFG,0xC0,0x40); // blind-mode timing recovery, <2% offset
    if(e==Error::Ok) e=put(reg::IOCFG1,0x30); // Keep shared SO/GPIO1 high-Z while idle/SPI is used
    if(e==Error::Ok) e=put(reg::IOCFG2,0x09); // GPIO2 = SERIAL_RX
    if(e==Error::Ok) e=put(reg::IOCFG0,0x30); // GPIO0 = HIGHZ, TX input is automatic
    if(e!=Error::Ok) return configFailure(e);
    serialMode_=true;
    return Error::Ok;
}
Error Cc1125::startSerialTransmit() {
    if(!serialMode_ || !profileValid_) return Error::NotConfigured;
    if(state_!=State::Idle || event_.kind!=EventKind::None) return Error::Busy;
    auto e=put(reg::IOCFG1,0x30); // Restore ordinary SO readiness before setup writes
    if(e==Error::Ok) e=modify(reg::SERIAL_STATUS,reg::SERIAL_STATUS_IOC_SYNC_PINS_EN,
                              reg::SERIAL_STATUS_IOC_SYNC_PINS_EN);
    if(e==Error::Ok) e=put(reg::IOCFG1,0x08); // GPIO1 = SERIAL_CLK
    if(e==Error::Ok) e=command(STX);
    if(e==Error::Ok) state_=State::Transmitting;
    else state_=State::Fault;
    return e;
}
Error Cc1125::startSerialReceive() {
    if(!serialMode_ || !profileValid_) return Error::NotConfigured;
    if(state_!=State::Idle || event_.kind!=EventKind::None) return Error::Busy;
    auto e=put(reg::IOCFG1,0x30);
    if(e==Error::Ok) e=modify(reg::SERIAL_STATUS,reg::SERIAL_STATUS_IOC_SYNC_PINS_EN,0);
    if(e==Error::Ok) e=put(reg::IOCFG1,0x08); // GPIO1 = SERIAL_CLK
    if(e==Error::Ok) e=command(SRX);
    if(e==Error::Ok) state_=State::Receiving;
    else state_=State::Fault;
    return e;
}
Error Cc1125::stopSerial() {
    if(!serialMode_) return Error::NotConfigured;
    if(state_!=State::Receiving && state_!=State::Transmitting) return Error::Busy;
    auto e=commandWithoutReady(SIDLE);
    if(e==Error::Ok) e=put(reg::IOCFG1,0x30); // Stop the clock pin before later SPI access
    state_=e==Error::Ok?State::Idle:State::Fault;
    return e;
}
Error Cc1125::configureModem(const ModemConfig& c, ActualModemConfig& actual) {
    auto e=configurationAllowed();
    if(e!=Error::Ok) return e;
    if(!profileValid_) return Error::NotConfigured;
    if(c.bitRate<1 || c.bitRate>100000 || !c.deviationHz || !c.bandwidthHz)
        return Error::InvalidArgument;
    const double clock=profile_.oscillatorHz;
    double best=std::numeric_limits<double>::max(), rate=0,dev=0,bw=0;
    uint32_t rateM=0; uint8_t rateE=0,devM=0,devE=0,bwCode=0;
    for(uint8_t exp=0;exp<16;++exp) {
        const double scale=std::ldexp(clock,exp?exp-39:-38);
        const double base=exp?1048576.0:0;
        const double m=std::round(c.bitRate/scale-base);
        if(m<0 || m>1048575) continue;
        const double r=(base+m)*scale, delta=std::fabs(r-c.bitRate);
        if(delta<best) { best=delta;rate=r;rateE=exp;rateM=uint32_t(m); }
    }
    if(!rate) return Error::InvalidArgument;
    best=std::numeric_limits<double>::max();
    for(uint8_t exp=0;exp<8;++exp) {
        const double scale=std::ldexp(clock,exp?exp-24:-23);
        const double base=exp?256.0:0;
        const double m=std::round(c.deviationHz/scale-base);
        if(m<0 || m>255) continue;
        const double d=(base+m)*scale, delta=std::fabs(d-c.deviationHz);
        if(delta<best) { best=delta;dev=d;devE=exp;devM=uint8_t(m); }
    }
    if(!dev) return Error::InvalidArgument;
    best=std::numeric_limits<double>::max();
    for(uint8_t adc=0;adc<2;++adc) for(uint8_t dec=1;dec<=44;++dec) {
        const double b=clock/(8.0*(adc?32:20)*dec), delta=std::fabs(b-c.bandwidthHz);
        if(delta<best) {best=delta;bw=b;bwCode=uint8_t((adc<<6)|dec);}
    }
    if(c.bandwidthHz<clock/(8*32*44) || c.bandwidthHz>clock/(8*20) ||
       bw<2*dev+rate || best/c.bandwidthHz>0.15) return Error::InvalidArgument;
    const RegisterValue values[]{ {reg::SYMBOL_RATE2,uint8_t((rateE<<4)|(rateM>>16))},
        {reg::SYMBOL_RATE1,uint8_t(rateM>>8)},{reg::SYMBOL_RATE0,uint8_t(rateM)},
        {reg::DEVIATION_M,devM},{reg::MODCFG_DEV_E,uint8_t(0x08|devE)},{reg::CHAN_BW,bwCode} };
    for(const auto& v:values) if(e==Error::Ok) e=put(v.address,v.value);
    if(e!=Error::Ok) return configFailure(e);
    actual={rate,dev,bw};
    return Error::Ok;
}
Error Cc1125::setFrequencyHz(uint32_t hz,uint32_t& actual) {
    auto e=configurationAllowed();
    if(e!=Error::Ok) return e;
    if(!profileValid_) return Error::NotConfigured;
    if(hz<profile_.minFrequencyHz || hz>profile_.maxFrequencyHz) return Error::InvalidArgument;
    uint8_t band=0;
    e=readRegister(reg::FS_CFG,band);
    if(e!=Error::Ok) return e;
    band &= 0x0F;
    if(band!=2 && band!=4 && band!=10) return Error::Unsupported;
    const uint32_t divider=2*band;
    const uint64_t word=(uint64_t(hz)*divider*65536+profile_.oscillatorHz/2)/profile_.oscillatorHz;
    if(word>0xFFFFFF) return Error::InvalidArgument;
    e=put(reg::FREQ2,uint8_t(word>>16));
    if(e==Error::Ok) e=put(reg::FREQ1,uint8_t(word>>8));
    if(e==Error::Ok) e=put(reg::FREQ0,uint8_t(word));
    if(e==Error::Ok) e=put(reg::FREQOFF1,0);
    if(e==Error::Ok) e=put(reg::FREQOFF0,0);
    if(e!=Error::Ok) return configFailure(e);
    actual=uint32_t((word*profile_.oscillatorHz+uint64_t(divider)*32768)/(uint64_t(divider)*65536));
    return calibrate();
}
Error Cc1125::setTxPower(uint8_t ramp) {
    auto e=configurationAllowed();
    if(e!=Error::Ok) return e;
    if(!profileValid_) return Error::NotConfigured;
    if(ramp>63) return Error::InvalidArgument;
    return configFailure(modify(reg::PA_CFG2,0x3F,ramp));
}
Error Cc1125::calibrate() {
    auto e=configurationAllowed();
    if(e!=Error::Ok) return e;
    if(!profileValid_) return Error::NotConfigured;
    return configFailure(calibrateHardware());
}
Error Cc1125::calibrateHardware() {
    // SWRZ039D: required for revision 0x21; also valid for 0x23 and later.
    uint8_t original=0;
    auto e=readRegister(reg::FS_CAL2,original);
    if(e!=Error::Ok) return e;
    if(original>253) return Error::InvalidArgument;
    constexpr uint16_t resultRegisters[]{reg::FS_VCO2,reg::FS_VCO4,reg::FS_CHP};
    uint8_t result[2][3]{};
    for(size_t pass=0;pass<2 && e==Error::Ok;++pass) {
        e=put(reg::FS_VCO2,0,false);
        if(e==Error::Ok) e=put(reg::FS_CAL2,uint8_t(original+(pass==0?2:0)),false);
        if(e==Error::Ok) e=command(SCAL);
        port_.delayUs(1000);
        if(e==Error::Ok) e=waitIdle();
        for(size_t i=0;i<3 && e==Error::Ok;++i) e=readRegister(resultRegisters[i],result[pass][i]);
    }
    const auto restored=put(reg::FS_CAL2,original,false);
    if(e!=Error::Ok) return e;
    if(restored!=Error::Ok) return restored;
    const auto chosen=result[0][0]>result[1][0]?0:1;
    for(size_t i=0;i<3 && e==Error::Ok;++i) e=put(resultRegisters[i],result[chosen][i]);
    return e;
}
Error Cc1125::startTransmit(const uint8_t* bytes,size_t length,uint32_t timeoutMs) {
    auto e=operationAllowed();
    if(e!=Error::Ok) return e;
    if(!bytes || !length || length>packet_.maxPayload || !validDeadline(timeoutMs) ||
       (packet_.lengthMode==LengthMode::Fixed && length!=packet_.maxPayload)) return Error::InvalidArgument;
    e=flush();
    if(e==Error::Ok) e=calibrateHardware();
    uint8_t data[MaxPayload+1]{};
    const size_t offset=packet_.lengthMode==LengthMode::Variable?1:0;
    data[0]=uint8_t(length);
    std::memcpy(data+offset,bytes,length);
    if(e==Error::Ok) e=transaction(0x3F,false,data,length+offset,true);
    started_=port_.millis();timeout_=timeoutMs;
    if(e==Error::Ok) e=command(STX);
    if(e!=Error::Ok) return fail(e);
    state_=State::Transmitting;
    return Error::Ok;
}
Error Cc1125::transmitBlocking(const uint8_t* data,size_t length,uint32_t timeoutMs) {
    auto e=startTransmit(data,length,timeoutMs);
    if(e!=Error::Ok) return e;
    while(state_==State::Transmitting) { process();port_.delayUs(100); }
    return getEvent().error;
}
Error Cc1125::startReceive(uint32_t timeoutMs) {
    auto e=operationAllowed();
    if(e!=Error::Ok) return e;
    if(!validDeadline(timeoutMs)) return Error::InvalidArgument;
    e=flush();
    if(e==Error::Ok) e=calibrateHardware();
    started_=port_.millis();timeout_=timeoutMs;
    if(e==Error::Ok) e=command(SRX);
    if(e!=Error::Ok) return fail(e);
    state_=State::Receiving;
    return Error::Ok;
}
Error Cc1125::readDiagnostics(Diagnostics& d) {
    auto e=readRegister(reg::MARCSTATE,d.marcState); d.marcState &= 0x1F;
    if(e==Error::Ok) e=readRegister(reg::NUM_TXBYTES,d.txBytes);
    if(e==Error::Ok) e=readRegister(reg::NUM_RXBYTES,d.rxBytes);
    return e;
}
Error Cc1125::readRssi(int16_t& dbm) {
    if(!profileValid_) return Error::NotConfigured;
    uint8_t low=0,high=0;
    auto e=readRegister(reg::RSSI0,low);
    if(e==Error::Ok) e=readRegister(reg::RSSI1,high);
    if(e!=Error::Ok) return e;
    if(!(low&1) || high==0x80) return Error::InvalidRssi;
    dbm=int16_t(int8_t(high))+profile_.rssiOffsetDb;
    return Error::Ok;
}
Error Cc1125::readTemperatureCelsius(TemperatureReading& reading,
                                    const TemperatureCalibration& calibration) {
    auto e=operationAllowed();
    if(e!=Error::Ok) return e;
    if(!port_.hasTemperatureAdc()) return Error::Unsupported;
    if(!std::isfinite(calibration.referenceCelsius) ||
       !std::isfinite(calibration.referenceMillivolts) ||
       !std::isfinite(calibration.millivoltsPerCelsius) ||
       calibration.referenceMillivolts<=0 || calibration.millivoltsPerCelsius<=0)
        return Error::InvalidArgument;
    e=waitIdle();
    if(e!=Error::Ok) return e;
    // Set analog routing first, GPIO1 analog mode last. Never cache temporary writes.
    constexpr uint16_t addresses[]{reg::ATEST,reg::ATEST_MODE,reg::GBIAS1,reg::IOCFG1};
    constexpr uint8_t values[]{0x2A,0x0C,0x07,0x80};
    uint8_t saved[4]{};
    for(size_t i=0;i<4;++i) {
        e=readRegister(addresses[i],saved[i]);if(e!=Error::Ok) return e;
    }
    for(size_t i=0;i<4 && e==Error::Ok;++i) {
        if(i==3) temperatureMode_=true; // Even a failed transfer may have changed IOCFG1
        e=put(addresses[i],values[i],false);
    }
    float mv=0;
    if(e==Error::Ok) {
        port_.delayUs(1000); // Conservative settling interval; no SPI while sampling
        const auto result=port_.readTemperatureMillivolts(mv);
        e=result==AnalogResult::Ok?Error::Ok:
            result==AnalogResult::Unsupported?Error::Unsupported:Error::Adc;
    }
    // Restore GPIO1 first, without relying on its analog voltage as CHIP_RDYn.
    auto restoration=put(reg::IOCFG1,saved[3],false);
    if(restoration==Error::Ok) temperatureMode_=false;
    for(size_t i=0;i<3;++i) {
        const auto r=put(addresses[i],saved[i],false);
        if(r!=Error::Ok) restoration=r;
    }
    // Verify all saved fields after digital SPI has been restored.
    if(restoration==Error::Ok) for(size_t i=0;i<4;++i) {
        uint8_t v=0;const auto r=readRegister(addresses[i],v);
        if(r!=Error::Ok || v!=saved[i]) {restoration=Error::RecoveryFailed;break;}
    }
    if(restoration!=Error::Ok) {
        // No normal operations until reset/reinitialization; keep the result untouched.
        temperatureMode_=true;
        state_=State::Fault;profileValid_=packetValid_=false;
        return Error::RecoveryFailed;
    }
    if(e!=Error::Ok) return e;
    const float c=calibration.referenceCelsius+
        (mv-calibration.referenceMillivolts)/calibration.millivoltsPerCelsius;
    if(!std::isfinite(mv) || !std::isfinite(c) || mv<=0 || c < -40 || c > 85)
        return Error::InvalidTemperature;
    reading={c,mv,calibration.calibrated};
    return Error::Ok;
}
void Cc1125::process() {
    if(state_!=State::Receiving && state_!=State::Transmitting) return;
    Diagnostics d{};
    auto e=readDiagnostics(d);
    if(e!=Error::Ok) {fail(e);return;}
    if(d.marcState==RxError) {fail(Error::RxOverflow);return;}
    if(d.marcState==TxError) {fail(Error::TxUnderflow);return;}
    if(state_==State::Transmitting && d.marcState==Idle && d.txBytes==0) {
        state_=State::Idle;++statistics_.txPackets;event_={EventKind::Transmitted,Error::Ok};return;
    }
    // RXOFF=IDLE guarantees an entire, stationary FIFO before reading.
    if(state_==State::Receiving && !faultRx_ && d.marcState==Idle && d.rxBytes) {
        uint8_t data[128]{};
        if(d.rxBytes>128) {fail(Error::MalformedPacket);return;}
        e=transaction(0x3F,true,data,d.rxBytes,true);
        if(e!=Error::Ok) {fail(e);return;}
        const size_t offset=packet_.lengthMode==LengthMode::Variable?1:0;
        const size_t length=offset?data[0]:packet_.maxPayload;
        if(!length || length>packet_.maxPayload || d.rxBytes!=offset+length+2) {fail(Error::MalformedPacket);return;}
        const uint8_t rssi=data[offset+length],quality=data[offset+length+1];
        const bool checked=packet_.crc!=CrcMode::Disabled;
        if(checked && !(quality&0x80)) {fail(Error::Crc);return;}
        std::memcpy(received_.data(),data+offset,length);
        packetInfo_={length,checked,checked && bool(quality&0x80),rssi!=0x80,
            int16_t(int16_t(int8_t(rssi))+profile_.rssiOffsetDb),uint8_t(quality&0x7F)};
        packetPending_=true;state_=State::Idle;++statistics_.rxPackets;
        event_={EventKind::PacketReceived,Error::Ok};return;
    }
    if(uint32_t(port_.millis()-started_)>=timeout_) fail(Error::Timeout);
}
Event Cc1125::getEvent() {const auto e=event_;event_={};return e;}
Error Cc1125::readPacket(uint8_t* dest,size_t capacity,PacketInfo& info) {
    if(!packetPending_) return Error::NoPacket;
    info=packetInfo_;
    if(!dest || capacity<info.length) return Error::BufferTooSmall;
    std::memcpy(dest,received_.data(),info.length);packetPending_=false;
    if(event_.kind==EventKind::PacketReceived) event_={};
    return packet_.rearmAfterRead ? startReceive(timeout_) : Error::Ok;
}
Error Cc1125::restore() {
    for(size_t i=0;i<CacheSize;++i) if(cached_[i]) {
        const uint16_t a=i<47?uint16_t(i):uint16_t(0x2F00+i-47);
        auto e=put(a,cache_[i],false);if(e!=Error::Ok) return e;
    }
    return Error::Ok;
}
Error Cc1125::recover() {
    if(state_==State::Sleeping) return Error::Busy;
    if(!profileValid_) {state_=State::Fault;return Error::NotConfigured;}
    packetPending_=faultRx_=false;event_={};
    state_=State::Idle;
    auto e=flush();
    if(e==Error::Ok) e=restore();
    if(e!=Error::Ok) {
        e=command(SRES);
        if(e==Error::Ok) e=waitIdle();
        if(e==Error::Ok) e=restore();
    }
    if(e!=Error::Ok) {state_=State::Fault;return Error::RecoveryFailed;}
    ++statistics_.recoveries;
    return Error::Ok;
}
Error Cc1125::fail(Error error) {
    switch(error) {
        case Error::Timeout:++statistics_.timeouts;break;
        case Error::RxOverflow:++statistics_.rxOverflows;break;
        case Error::TxUnderflow:++statistics_.txUnderflows;break;
        case Error::Crc:++statistics_.crcErrors;break;
        default:break;
    }
    const auto recovery=recover();
    event_={EventKind::Error,recovery==Error::Ok?error:Error::RecoveryFailed};
    return event_.error;
}
Error Cc1125::cancel() {
    if(state_==State::Sleeping) return Error::Busy;
    if(state_==State::Uninitialized || state_==State::Fault) return Error::NotConfigured;
    if(serialMode_ && (state_==State::Receiving || state_==State::Transmitting))
        return stopSerial();
    auto e=flush();
    if(e!=Error::Ok) return fail(e);
    if(faultRx_) {e=restore();if(e!=Error::Ok) return fail(e);}
    faultRx_=packetPending_=false;event_={};state_=State::Idle;return Error::Ok;
}
Error Cc1125::stopReceive() {return state_==State::Receiving?cancel():Error::Busy;}
Error Cc1125::idle() {return cancel();}
Error Cc1125::sleep() {
    auto e=configurationAllowed();if(e!=Error::Ok) return e;
    if(!profileValid_ || (!packetValid_ && !serialMode_)) return Error::NotConfigured;
    e=command(SPWD);
    if(e==Error::Ok) state_=State::Sleeping;
    return e;
}
Error Cc1125::wake() {
    if(state_!=State::Sleeping) return Error::Busy;
    state_=State::Idle;
    auto e=command(SNOP);
    if(e==Error::Ok) e=waitIdle();
    if(e==Error::Ok) e=restore(); // Restore non-retained profile registers too
    if(e!=Error::Ok) return fail(e);
    return Error::Ok;
}
Error Cc1125::startFifoFaultTest(FifoFault fault,uint32_t timeoutMs) {
#if defined(CC1125_ENABLE_FAULT_TESTS) && CC1125_ENABLE_FAULT_TESTS
    auto e=operationAllowed();if(e!=Error::Ok) return e;
    if(!validDeadline(timeoutMs) || packet_.lengthMode!=LengthMode::Variable ||
       packet_.maxPayload<19) return Error::InvalidArgument;
    e=flush();
    if(e!=Error::Ok) return fail(e);
    e=calibrateHardware();
    if(e!=Error::Ok) return fail(e);
    started_=port_.millis();timeout_=timeoutMs;
    if(fault==FifoFault::TxUnderflow) {
        uint8_t incomplete[]{19,0xA5,0x5A,0x01}; // Advertise 19; supply only 3!
        e=transaction(0x3F,false,incomplete,sizeof(incomplete),true);
        if(e==Error::Ok) e=command(STX);
        state_=State::Transmitting;
    } else {
        // Receive repeated packets without draining FIFO. Test write is NOT cached.
        e=put(reg::RFEND_CFG1,0x3F,false);
        if(e==Error::Ok) e=command(SRX);
        faultRx_=true;state_=State::Receiving;
    }
    return e==Error::Ok?e:fail(e);
#else
    (void)fault;(void)timeoutMs;return Error::Unsupported;
#endif
}
}
