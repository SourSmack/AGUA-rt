#pragma once

#include <cstdint>
#include <etl/string.h>
#include <etl/circular_buffer.h>
#include <etl/circular_iterator.h>
#include "driver/uart.h"

#include "Mission.hpp"
#include "Courier.hpp"
#include "baseUart.hpp"

template<
    class Message_t,
    size_t AnswerBuffSize,
    // TODO implementation has to have DestinationAvailable to check wheter .begin() == .end() 
    class Courier_t
>
class SynchEsp : Uart<SynchEsp<Message_t, AnswerBuffSize, Courier_t>> {
private:
    uart_config_t uartCfg;
    uart_port_t uartNum;
    int rxPin{ 0 };
    int txPin{ 0 };

    Courier_t &answerCourier;

    uint16_t messageSize{ 0 };
    using  TAnswerBuffer = etl::circular_buffer<Message_t, AnswerBuffSize> ;
    // add iterator for last read message_t  and for newest 
    TAnswerBuffer answerBuffer{};

    TAnswerBuffer::iterator  lastRead  = answerBuffer.begin() ; 


    void verifyCourier(){
        auto result = answerCourier.verifyStatus();
        /* 
           check whether a failure happened


         */
    }

public:
    SynchEsp(uart_config_t p_uartCfg,
             uart_port_t p_uartNum,
             int p_rxPin,
             int p_txPin,
             Courier_t &p_answerCourier,
             uint16_t p_messageSize);

    enum {
        next = 0   ,
        newest = 1 << 1  } ;

    // should always be patternRecognition for Message_t 
    bool recieve(Message_t * destination ,  uint8_t mode =  next  ){
        if  ( !destination) return false ;
        // TODO: check whether it was already read 
        if ( mode == newest ){  *destination = answerBuffer.back() ;  return true ;} 
        *destination = *lastRead ; 
        if ( (lastRead + 1)  != answerBuffer.begin() ) ++lastRead ;
        return true; 

    }
};
#include "SynchEsp.cpp"
