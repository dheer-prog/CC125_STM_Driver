#include "radio_app.h"
#include "Cc1125.hpp"
#include "Registers.hpp"
#include "Profiles/Studio1k2.hpp"
#include "Profiles/Studio50k.hpp"
#include "Profiles/UserProfile.hpp"
#include "Stm32RadioPort.hpp"
#include "FrameBridge.hpp"
#include "Fx25Codec.hpp"
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

extern "C" UART_HandleTypeDef huart2;
namespace {
uint8_t uartByte=0;
uint8_t uartRing[512]{};
volatile uint16_t uartHead=0,uartTail=0;
volatile bool uartOverflow=false;
radio::Stm32RadioPort port(false); // RESET_N not assumed connected
radio::Cc1125 chip(port);
frame::fx25::StreamDecoder fx25Stream;
enum class Mode { Idle, Rx, Burst, Ping, Pong };
Mode mode=Mode::Idle;
char line[300]{};
size_t lineLength=0;
bool discardLine=false;
uint8_t sent[radio::Cc1125::MaxPayload]{};
size_t sentLength=0;
uint8_t sentRadio[radio::Cc1125::MaxPayload]{};
size_t sentRadioLength=0;
uint32_t remaining=0,sequence=0,nextAction=0;
bool waitingReply=false;
uint32_t acknowledged=0,replyTimeouts=0,unexpectedReplies=0;
uint32_t replyStarted=0;
uint32_t serialTxCount=0,serialRxCount=0,fx25DecodeErrors=0;
bool rxLastLevel=true;

void log(const char* format,...) {
    char buffer[384];va_list args;va_start(args,format);
    const int n=vsnprintf(buffer,sizeof(buffer),format,args);va_end(args);
    if(n>0) HAL_UART_Transmit(&huart2,reinterpret_cast<uint8_t*>(buffer),
        uint16_t(n<int(sizeof(buffer))?n:sizeof(buffer)-1),200);
}
void status(const char* action,radio::Error e) {log("%s: %s\r\n",action,radio::errorName(e));}
void packetLog(const char* label,const uint8_t* data,size_t length) {
    // Bounded formatting; even maximum payload fits.
    char hex[radio::Cc1125::MaxPayload*2+1]{};
    const char digits[]="0123456789ABCDEF";
    for(size_t i=0;i<length;++i) {hex[2*i]=digits[data[i]>>4];hex[2*i+1]=digits[data[i]&15];}
    log("%s len=%u HEX=%s\r\n",label,unsigned(length),hex);
}
radio::Error loadProfile(const radio::Profile& p) {
    radio_serial_stop();fx25Stream.reset();
    mode=Mode::Idle;waitingReply=false;
    auto e=chip.reset();
    if(e==radio::Error::Ok) e=chip.applyProfile(p);
    if(e==radio::Error::Ok) e=chip.calibrate();
    if(e==radio::Error::Ok) e=chip.configureSynchronousSerial();
    return e;
}
void help() {
    log("Commands (newline terminated):\r\n"
        "help | init | status | temp | rx | stop | tx <hex payload> | send19\r\n"
        "freq <Hz> | modem <bps> <deviationHz> <bandwidthHz> | power <0..63>\r\n"
        "profile <user|1k2|50k> | sleep | wake | burst <count> | ping <count> | pong\r\n"
        "FX.25 uses software flags/tag/RS-64 with direct CC1125 serial mode.\r\n");
}
radio::Error startSerialRx() {
    rxLastLevel=true; // NRZI idle/mark reference; stream search tolerates startup phase.
    radio_serial_begin_rx();
    const auto e=chip.startSerialReceive();
    if(e!=radio::Error::Ok) radio_serial_stop();
    return e;
}
radio::Error stopSerial() {
    const auto state=chip.getState();
    radio_serial_stop();
    if(state==radio::State::Receiving || state==radio::State::Transmitting)
        return chip.stopSerial();
    return radio::Error::Ok;
}
void sendPayload(const uint8_t* data,size_t size) {
    uint8_t framed[radio::Cc1125::MaxPayload]{};
    size_t framedSize=0;
    if(!frame::encode(data,size,framed,sizeof(framed),framedSize)) {
        log("Frame encode failed\r\n");return;
    }
    if(chip.getState()!=radio::State::Idle) {log("Radio busy; stop or finish RX first\r\n");return;}
    std::memcpy(sent,data,size);sentLength=size;
    std::memcpy(sentRadio,framed,framedSize);sentRadioLength=framedSize;
    packetLog("FX.25 TX stream",sentRadio,sentRadioLength);
    radio_serial_begin_tx(sentRadio,sentRadioLength);
    const auto e=chip.startSerialTransmit();
    if(e!=radio::Error::Ok) {radio_serial_stop();status("TX",e);}
}
int hexNibble(char c) {
    if(c>='0' && c<='9') return c-'0';
    if(c>='a' && c<='f') return c-'a'+10;
    if(c>='A' && c<='F') return c-'A'+10;
    return -1;
}
bool number(const char* text,uint32_t& value,int base=10) {
    if(!text || !*text || *text=='-') return false;
    char* end=nullptr;
    const auto n=std::strtoull(text,&end,base);
    if(*end || n>0xFFFFFFFFULL) return false;
    value=uint32_t(n);return true;
}
void command(char* text) {
    char* name=std::strtok(text," \t");if(!name) return;
    char* a=std::strtok(nullptr," \t");char* b=std::strtok(nullptr," \t");
    char* c=std::strtok(nullptr," \t");char* extra=std::strtok(nullptr," \t");
    if(extra) {log("Too many arguments\r\n");return;}
    if(!std::strcmp(name,"help")) {help();return;}
    if(!std::strcmp(name,"status")) {
        const auto& s=chip.getStatistics();
        log("state=%u FX25 serial; TX=%lu RX=%lu FEC/FCS decode errors=%lu\r\n",unsigned(chip.getState()),
            (unsigned long)serialTxCount,(unsigned long)serialRxCount,(unsigned long)fx25DecodeErrors);
        log("driver TX=%lu RX=%lu timeout=%lu recoveries=%lu\r\n",
            (unsigned long)s.txPackets,(unsigned long)s.rxPackets,
            (unsigned long)s.timeouts,(unsigned long)s.recoveries);
        log("ping ACK=%lu replyTimeout=%lu unexpected=%lu\r\n",(unsigned long)acknowledged,
            (unsigned long)replyTimeouts,(unsigned long)unexpectedReplies);return;
    }
    if(!std::strcmp(name,"stop")) {mode=Mode::Idle;waitingReply=false;fx25Stream.reset();status("stop",stopSerial());return;}
    if(!std::strcmp(name,"init")) {
        if(!frame::set_addr("NOCALL",0)) {log("AX.25 default source address setup failed\r\n");return;}
        status("init",loadProfile(radio::profiles::user));return;
    }
    if(!std::strcmp(name,"profile")) {
        if(a && (!std::strcmp(a,"user") || !std::strcmp(a,"1k2") || !std::strcmp(a,"50k"))) {
            status("profile",loadProfile(!std::strcmp(a,"user")?radio::profiles::user:
                !std::strcmp(a,"1k2")?radio::profiles::studio1k2:radio::profiles::studio50k));
            log("Default carrier ~869224854 Hz; use freq to match Studio. FX.25 framing is software-generated.\r\n");
        } else log("Use profile user, profile 1k2 or profile 50k\r\n");
        return;
    }
    if(!std::strcmp(name,"rx") || !std::strcmp(name,"pong")) {
        if(chip.getState()!=radio::State::Idle) {log("Stop radio first\r\n");return;}
        fx25Stream.reset();
        const auto e=startSerialRx();
        if(e==radio::Error::Ok) mode=!std::strcmp(name,"rx")?Mode::Rx:Mode::Pong;
        status(name,e);return;
    }
    if(!std::strcmp(name,"sleep")) {status(name,chip.sleep());return;}
    if(!std::strcmp(name,"temp")) {
        if(mode!=Mode::Idle) {log("Use stop before temp; GPIO1 serial clock shares PA1\r\n");return;}
        radio::TemperatureReading reading{};
        const auto e=chip.readTemperatureCelsius(reading);
        status("temp",e);
        if(e==radio::Error::Ok) {
            // Avoid requiring newlib floating-point printf support.
            const int centi=int(reading.celsius*100.0f+(reading.celsius>=0?0.5f:-0.5f));
            const unsigned magnitude=unsigned(centi<0?-centi:centi);
            const unsigned microvolts=unsigned(reading.millivolts*1000.0f+0.5f);
            log("CC1125 temperature=%s%u.%02u C voltage=%u.%03u mV (%s)\r\n",
                centi<0?"-":"",magnitude/100,magnitude%100,microvolts/1000,microvolts%1000,
                reading.calibrated?"calibrated":"typical estimate; not calibrated");
        }
        return;
    }
    if(!std::strcmp(name,"wake")) {status(name,chip.wake());return;}
    if(!std::strcmp(name,"faulttx") || !std::strcmp(name,"faultrx")) {log("FIFO fault tests are unavailable in FX.25 serial mode\r\n");return;}
    if(!std::strcmp(name,"tx")) {
        uint8_t bytes[radio::Cc1125::MaxPayload]{};
        const size_t n=a?std::strlen(a):0;
        if(!n || n%2 || n>frame::MaxInfoPayload*2 || b) {
            log("Use tx followed by 1..%u bytes of contiguous hex\r\n",unsigned(frame::MaxInfoPayload));return;
        }
        for(size_t i=0;i<n/2;++i) {
            const int h=hexNibble(a[2*i]),l=hexNibble(a[2*i+1]);
            if(h<0 || l<0) {log("Invalid hex\r\n");return;} bytes[i]=uint8_t(h*16+l);
        }
        sendPayload(bytes,n/2);return;
    }
    if(!std::strcmp(name,"send19")) {
        uint8_t bytes[19];for(uint8_t i=0;i<19;++i) bytes[i]=i;
        sendPayload(bytes,19);return;
    }
    uint32_t x=0,y=0,z=0;
    if(!number(a,x,!std::strcmp(name,"sync")?16:10)) {log("Missing/invalid argument; type help\r\n");return;}
    if(!std::strcmp(name,"burst") || !std::strcmp(name,"ping")) {
        if(!x || x>100000 || chip.getState()!=radio::State::Idle) {log("Stop radio first; count 1..100000\r\n");return;}
        mode=!std::strcmp(name,"burst")?Mode::Burst:Mode::Ping;remaining=x;sequence=0;
        waitingReply=false;acknowledged=replyTimeouts=unexpectedReplies=0;nextAction=HAL_GetTick();return;
    }
    if(!std::strcmp(name,"freq")) {
        const auto e=chip.setFrequencyHz(x,y);status(name,e);
        if(e==radio::Error::Ok) log("Actual carrier %lu Hz\r\n",(unsigned long)y);
        return;
    }
    if(!std::strcmp(name,"power")) {status(name,x<=63?chip.setTxPower(uint8_t(x)):radio::Error::InvalidArgument);return;}
    if(!std::strcmp(name,"modem")) {
        radio::ActualModemConfig actual{};
        const auto e=number(b,y)&&number(c,z)?chip.configureModem({x,y,z},actual):radio::Error::InvalidArgument;
        status(name,e);
        if(e==radio::Error::Ok) log("Actual bps=%lu dev=%lu Hz BW=%lu Hz; analog tuning remains profile-specific\r\n",
            (unsigned long)actual.bitRate,(unsigned long)actual.deviationHz,(unsigned long)actual.bandwidthHz);return;
    }
    log("Unknown command or invalid argument; type help\r\n");
}
// 'length' has a string first argument and is handled before numeric commands.
void dispatch(char* text) {
    command(text);
}
}
extern "C" void radio_app_init(void) {
    radio_board_init();
    HAL_NVIC_SetPriority(USART2_IRQn,6,0);HAL_NVIC_EnableIRQ(USART2_IRQn);
    HAL_UART_Receive_IT(&huart2,&uartByte,1);
    log("\r\nCC1125 F411RE FX.25 serial console, 115200 8N1\r\n");
    // Change this default local/source callsign and SSID when assigning this node an AX.25 address.
    if(frame::set_addr("NOCALL",0)) log("AX.25 default source address set to NOCALL-0\r\n");
    else log("AX.25 default source address setup failed\r\n");
    status("init",loadProfile(radio::profiles::user));
    radio::Identity id{};const auto e=chip.readIdentity(id);
    log("part=%02X revision=%02X (%s)\r\n",id.part,id.revision,radio::errorName(e));
    log("Profile: 1.2 kbps 2-GFSK, ~4 kHz deviation, 15.625 kHz BW, ~869224854 Hz\r\n"
        "FX.25-64 software stream: 4 flags + Tag 07 + RS(96,64) + 2 flags; no CC packet engine.\r\n");
    help();
}
extern "C" void radio_app_process(void) {
    const auto now=HAL_GetTick();
    uint8_t bit=0,block[frame::fx25::BlockBytes]{};
    unsigned consumed=0;
    while(consumed++<512 && radio_serial_take_rx_bit(&bit)) {
        const bool level=bit!=0;
        const bool decoded=level==rxLastLevel; // NRZI: no transition is one, transition is zero.
        rxLastLevel=level;
        if(!fx25Stream.pushBit(decoded,block)) continue;
        uint8_t recovered[frame::fx25::BlockBytes]{};
        std::memcpy(recovered,block,sizeof(block));
        frame::AX_payload payload{};
        if(!frame::decode(recovered,sizeof(recovered),payload)) {
            ++fx25DecodeErrors;log("FX.25 block rejected: RS/AX.25 FCS/frame check failed\r\n");
            continue;
        }
        ++serialRxCount;
        packetLog("RX AX.25 payload",payload.actual_bytes,payload.cap);
        if(mode==Mode::Pong) {
            status("stop RX",stopSerial());
            sendPayload(payload.actual_bytes,payload.cap);
        } else if(mode==Mode::Ping && waitingReply) {
            if(payload.cap==sentLength && !std::memcmp(payload.actual_bytes,sent,sentLength)) {
                ++acknowledged;waitingReply=false;
                status("stop RX",stopSerial());nextAction=HAL_GetTick()+500;
            } else ++unexpectedReplies;
        }
    }

    if(radio_serial_tx_complete()) {
        ++serialTxCount;packetLog("FX.25 TX complete",sentRadio,sentRadioLength);
        HAL_GPIO_TogglePin(GPIOA,GPIO_PIN_5);
        const auto e=stopSerial();
        if(e!=radio::Error::Ok) status("stop TX",e);
        if(mode==Mode::Ping) {
            waitingReply=true;replyStarted=HAL_GetTick();
            status("wait ACK",startSerialRx());
        } else if(mode==Mode::Pong) status("listen",startSerialRx());
        else if(mode==Mode::Burst) nextAction=HAL_GetTick()+500;
    }

    if(mode==Mode::Ping && waitingReply && uint32_t(now-replyStarted)>=3000) {
        ++replyTimeouts;waitingReply=false;status("reply timeout",stopSerial());
        nextAction=HAL_GetTick()+500;
    }
    if((mode==Mode::Burst || mode==Mode::Ping) && !waitingReply && chip.getState()==radio::State::Idle &&
       int32_t(HAL_GetTick()-nextAction)>=0) {
        if(!remaining) {mode=Mode::Idle;log("Run complete; type status for counters\r\n");}
        else {
            uint8_t bytes[19]{};bytes[0]=uint8_t(sequence>>24);bytes[1]=uint8_t(sequence>>16);
            bytes[2]=uint8_t(sequence>>8);bytes[3]=uint8_t(sequence);
            for(size_t i=4;i<sizeof(bytes);++i) bytes[i]=uint8_t(i);
            ++sequence;--remaining;sendPayload(bytes,sizeof(bytes));nextAction=HAL_GetTick()+500;
        }
    }
    if(uartOverflow) {uartOverflow=false;discardLine=true;}
    if(uartTail!=uartHead) {
        const uint8_t byte=uartRing[uartTail];uartTail=uint16_t((uartTail+1)%sizeof(uartRing));
        if(byte=='\r' || byte=='\n') {
            if(!discardLine && lineLength) {line[lineLength]=0;dispatch(line);}
            if(discardLine) log("Command too long, discarded\r\n");
            lineLength=0;discardLine=false;
        } else if(byte==8 || byte==127) {if(lineLength) --lineLength;}
        else if(byte>=32 && byte<127 && !discardLine) {
            if(lineLength+1<sizeof(line)) line[lineLength++]=char(byte);else discardLine=true;
        }
    }
}
extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef* uart) {
    if(uart->Instance!=USART2) return;
    const uint16_t next=uint16_t((uartHead+1)%sizeof(uartRing));
    if(next!=uartTail) {uartRing[uartHead]=uartByte;__DMB();uartHead=next;}
    else uartOverflow=true;
    HAL_UART_Receive_IT(uart,&uartByte,1);
}
extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef* uart) {
    if(uart->Instance==USART2) {uartOverflow=true;HAL_UART_Receive_IT(uart,&uartByte,1);}
}
