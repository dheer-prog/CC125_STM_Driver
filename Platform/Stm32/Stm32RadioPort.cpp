#include "Stm32RadioPort.hpp"
extern "C" void Error_Handler(void);
namespace {
SPI_HandleTypeDef radioSpi{};
enum class SerialDirection : uint8_t { Stopped, Tx, Rx, ClockTest };
volatile SerialDirection serialDirection=SerialDirection::Stopped;
const uint8_t* serialTxBytes=nullptr;
volatile uint32_t serialTxBits=0,serialTxIndex=0;
volatile bool serialTxDone=false;
volatile bool serialTxLevel=true; // NRZI mark state: one holds level, zero toggles it
volatile uint32_t serialClockTestRisingEdges=0;
constexpr uint16_t SerialRxRingSize=2048;
volatile uint8_t serialRxRing[SerialRxRingSize]{};
volatile uint16_t serialRxHead=0,serialRxTail=0;
}
extern "C" void radio_board_init(void) {
    __HAL_RCC_GPIOA_CLK_ENABLE();__HAL_RCC_GPIOB_CLK_ENABLE();__HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_SPI2_CLK_ENABLE();__HAL_RCC_TIM2_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_12,GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOC,GPIO_PIN_7,GPIO_PIN_SET);
    GPIO_InitTypeDef gpio{};
    gpio.Pin=GPIO_PIN_12;gpio.Mode=GPIO_MODE_OUTPUT_PP;gpio.Pull=GPIO_NOPULL;
    gpio.Speed=GPIO_SPEED_FREQ_HIGH;HAL_GPIO_Init(GPIOB,&gpio);
    gpio.Pin=GPIO_PIN_7;HAL_GPIO_Init(GPIOC,&gpio);
    gpio.Pin=GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15;gpio.Mode=GPIO_MODE_AF_PP;
    gpio.Alternate=GPIO_AF5_SPI2;HAL_GPIO_Init(GPIOB,&gpio);
    gpio.Pin=GPIO_PIN_0;gpio.Mode=GPIO_MODE_INPUT;gpio.Pull=GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA,&gpio);
    gpio.Pin=GPIO_PIN_1;gpio.Mode=GPIO_MODE_IT_RISING_FALLING;gpio.Pull=GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA,&gpio); // CC1125 GPIO1 SERIAL_CLK
    gpio.Pin=GPIO_PIN_0;gpio.Mode=GPIO_MODE_OUTPUT_PP;gpio.Pull=GPIO_NOPULL;
    gpio.Speed=GPIO_SPEED_FREQ_HIGH;HAL_GPIO_Init(GPIOB,&gpio); // CC1125 GPIO0 serial TX data
    __HAL_RCC_ADC1_CLK_ENABLE();
    HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4);
    HAL_NVIC_SetPriority(SysTick_IRQn,0,0);
    HAL_NVIC_SetPriority(EXTI1_IRQn,5,0);HAL_NVIC_EnableIRQ(EXTI1_IRQn);
    radioSpi.Instance=SPI2;
    radioSpi.Init.Mode=SPI_MODE_MASTER;
    radioSpi.Init.Direction=SPI_DIRECTION_2LINES;
    radioSpi.Init.DataSize=SPI_DATASIZE_8BIT;
    radioSpi.Init.CLKPolarity=SPI_POLARITY_LOW;
    radioSpi.Init.CLKPhase=SPI_PHASE_1EDGE;
    radioSpi.Init.NSS=SPI_NSS_SOFT;
    radioSpi.Init.BaudRatePrescaler=SPI_BAUDRATEPRESCALER_32;
    radioSpi.Init.FirstBit=SPI_FIRSTBIT_MSB;
    radioSpi.Init.TIMode=SPI_TIMODE_DISABLE;
    radioSpi.Init.CRCCalculation=SPI_CRCCALCULATION_DISABLE;
    radioSpi.Init.CRCPolynomial=7;
    if(HAL_SPI_Init(&radioSpi)!=HAL_OK) Error_Handler();
    // APB1 timers run at 2*PCLK1 when APB1 is divided.
    const uint32_t timerClock=HAL_RCC_GetPCLK1Freq()*((RCC->CFGR & RCC_CFGR_PPRE1)?2u:1u);
    TIM2->CR1=0;TIM2->PSC=timerClock/1000000u-1u;TIM2->ARR=0xFFFFFFFF;
    TIM2->EGR=TIM_EGR_UG;TIM2->SR=0;TIM2->CR1=TIM_CR1_CEN;
}
extern "C" void HAL_GPIO_EXTI_Callback(uint16_t pin) {
    if(pin==GPIO_PIN_1) {
        const bool rising=HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_1)==GPIO_PIN_SET;
        if(serialDirection==SerialDirection::Tx) {
            if(!rising) {
                const uint32_t index=serialTxIndex;
                const bool bit=index<serialTxBits &&
                    ((serialTxBytes[index/8]>>(index%8))&1u);
                if(!bit) serialTxLevel=!serialTxLevel;
                HAL_GPIO_WritePin(GPIOB,GPIO_PIN_0,serialTxLevel?GPIO_PIN_SET:GPIO_PIN_RESET);
            } else if(serialTxIndex<serialTxBits && ++serialTxIndex==serialTxBits) {
                serialTxDone=true;
                serialDirection=SerialDirection::Stopped;
            }
        } else if(serialDirection==SerialDirection::Rx && rising) {
            const uint16_t next=uint16_t((serialRxHead+1)%SerialRxRingSize);
            if(next!=serialRxTail) {
                serialRxRing[serialRxHead]=HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_0)==GPIO_PIN_SET;
                __DMB();serialRxHead=next;
            }
        } else if(serialDirection==SerialDirection::ClockTest && rising) {
            ++serialClockTestRisingEdges;
        }
    }
}
extern "C" void radio_serial_begin_tx(const uint8_t* bytes,size_t length) {
    const auto mask=__get_PRIMASK();__disable_irq();
    serialTxBytes=bytes;serialTxBits=uint32_t(length*8);serialTxIndex=0;
    serialTxDone=false;serialTxLevel=true;serialDirection=SerialDirection::Tx;
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_0,GPIO_PIN_SET); // NRZI mark before the first clock edge
    if(!mask) __enable_irq();
}
extern "C" bool radio_serial_tx_complete(void) {
    const auto mask=__get_PRIMASK();__disable_irq();
    const bool done=serialTxDone;serialTxDone=false;
    if(!mask) __enable_irq();
    return done;
}
extern "C" void radio_serial_begin_rx(void) {
    const auto mask=__get_PRIMASK();__disable_irq();
    serialRxHead=serialRxTail=0;serialDirection=SerialDirection::Rx;
    if(!mask) __enable_irq();
}
extern "C" bool radio_serial_take_rx_bit(uint8_t* bit) {
    if(!bit || serialRxTail==serialRxHead) return false;
    *bit=serialRxRing[serialRxTail];
    __DMB();serialRxTail=uint16_t((serialRxTail+1)%SerialRxRingSize);
    return true;
}
extern "C" void radio_serial_begin_clock_test(void) {
    const auto mask=__get_PRIMASK();__disable_irq();
    serialClockTestRisingEdges=0;
    EXTI->PR=GPIO_PIN_1;
    serialDirection=SerialDirection::ClockTest;
    if(!mask) __enable_irq();
}
extern "C" uint32_t radio_serial_clock_test_edges(void) {
    const auto mask=__get_PRIMASK();__disable_irq();
    const uint32_t edges=serialClockTestRisingEdges;
    if(!mask) __enable_irq();
    return edges;
}
extern "C" void radio_serial_stop(void) {
    const auto mask=__get_PRIMASK();__disable_irq();
    serialDirection=SerialDirection::Stopped;serialTxBytes=nullptr;
    serialTxBits=serialTxIndex=0;serialTxDone=false;serialRxHead=serialRxTail=0;
    if(!mask) __enable_irq();
}
namespace radio {
void Stm32RadioPort::select(bool active) {HAL_GPIO_WritePin(GPIOB,GPIO_PIN_12,active?GPIO_PIN_RESET:GPIO_PIN_SET);}
bool Stm32RadioPort::ready() const {return HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_14)==GPIO_PIN_RESET;}
bool Stm32RadioPort::transfer(const uint8_t* tx,uint8_t* rx,size_t size,uint32_t timeoutMs) {
    return HAL_SPI_TransmitReceive(&radioSpi,const_cast<uint8_t*>(tx),rx,uint16_t(size),timeoutMs)==HAL_OK;
}
void Stm32RadioPort::resetPin(bool asserted) {
    if(resetConnected_) HAL_GPIO_WritePin(GPIOC,GPIO_PIN_7,asserted?GPIO_PIN_RESET:GPIO_PIN_SET);
}
void Stm32RadioPort::delayUs(uint32_t us) {
    const auto start=TIM2->CNT;
    while(uint32_t(TIM2->CNT-start)<us) {__NOP();}
}
AnalogResult Stm32RadioPort::readTemperatureMillivolts(float& millivolts) {
    // ADC1 is owned exclusively by this adapter. PA1 remains analog even during SPI.
    if((ADC1->CR2 & ADC_CR2_ADON) || HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_12)!=GPIO_PIN_SET)
        return AnalogResult::Failed;
    GPIO_InitTypeDef gpio{};
    gpio.Pin=GPIO_PIN_14;gpio.Mode=GPIO_MODE_ANALOG;gpio.Pull=GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB,&gpio); // Disable digital input loading on the shared SO net
    gpio.Pin=GPIO_PIN_1;gpio.Mode=GPIO_MODE_ANALOG;gpio.Pull=GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA,&gpio); // Temporarily sample the GPIO1 temperature output
    const uint32_t savedCommon=ADC1_COMMON->CCR;
    ADC1_COMMON->CCR=(savedCommon & ~ADC_CCR_ADCPRE)|ADC_CCR_ADCPRE_0|ADC_CCR_TSVREFE;
    ADC1->CR1=0;ADC1->CR2=0;ADC1->SQR1=0;ADC1->SQR2=0;
    ADC1->SMPR1=ADC_SMPR1_SMP17; // 480 cycles for VREFINT
    ADC1->SMPR2=ADC_SMPR2_SMP1;  // 480 cycles for high-impedance sensor
    ADC1->CR2=ADC_CR2_ADON;
    delayUs(1000);
    const uint32_t start=millis();
    auto sample=[&](uint8_t channel,uint16_t& value) {
        ADC1->SQR3=channel;ADC1->SR=0;ADC1->CR2|=ADC_CR2_SWSTART;
        while(!(ADC1->SR & ADC_SR_EOC)) {
            if(uint32_t(millis()-start)>=20) return false;
        }
        value=uint16_t(ADC1->DR);return true;
    };
    auto average=[&](uint8_t channel,uint32_t& total) {
        uint16_t value=0;
        if(!sample(channel,value)) return false; // Discard first conversion after mux change
        total=0;
        for(unsigned i=0;i<32;++i) {
            if(!sample(channel,value)) return false;
            total+=value;
        }
        return true;
    };
    uint32_t reference=0,sensor=0;
    const bool success=average(17,reference) && average(1,sensor);
    ADC1->CR2=0;ADC1->SR=0;ADC1_COMMON->CCR=savedCommon;
    gpio.Mode=GPIO_MODE_IT_RISING_FALLING;gpio.Pull=GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA,&gpio); // Restore the serial clock input on every exit
    gpio.Pin=GPIO_PIN_14;gpio.Mode=GPIO_MODE_AF_PP;gpio.Alternate=GPIO_AF5_SPI2;
    gpio.Speed=GPIO_SPEED_FREQ_HIGH;HAL_GPIO_Init(GPIOB,&gpio);
    // STM32F411 factory VREFINT sample at VDDA=3.3 V, DS10314 table 75.
    const uint16_t calibration=*reinterpret_cast<const uint16_t*>(0x1FFF7A2AUL);
    if(!success || !reference || !calibration || calibration==0xFFFF) return AnalogResult::Failed;
    const float vdda=3300.0f*calibration*32.0f/reference;
    if(vdda<2000 || vdda>3600) return AnalogResult::Failed;
    millivolts=(sensor/32.0f)*vdda/4095.0f;
    return AnalogResult::Ok;
}
}
