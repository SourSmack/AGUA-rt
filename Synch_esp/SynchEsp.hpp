#pragma once

#include <cstdint>
#include <etl/string.h>
#include <etl/circular_buffer.h>
#include <etl/circular_iterator.h>
#include "driver/uart.h"

#include "Mission.hpp"
#include "Courier.hpp"
#include "baseUart.hpp"
/* template<
    class Mission_t  ,
    class Self,
    bool (*TransportData)(Self&),
    bool (*DestinationAvailable)(Self&) = nullptr,
    bool (*SourceAvailable)(Self&) = nullptr
>*/

// SynchEsp< etl::string , 20 ,  Mission<TaskHandle_T> >   

template< class self >
inline constexpr bool updateLastRead( self& instance ){
    // code 
}

template<
    class Message_t,
    size_t AnswerBuffSize,
    template<class _mission_t , class _self , bool(*_transportData)(_self&) , bool(*_destinationAvailable)(_self&) = nullptr , bool(*_sourceAvailable)(_self&) = nullptr > class Courier_t   ,
    bool (*DestinationAvailable)(auto&) = updateLastRead 
>
class SynchEsp : public  Uart<SynchEsp<Message_t, AnswerBuffSize,   Courier_t>> {
private:
    using Courier_t = Courier_t< gdybyDałosiejakowyciagnac ,  SynchEsp  , ... > ;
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

    enum class Mode : uint8_t {
        next = 0   ,
        newest = 1 << 1  } ;

    // should always be patternRecognition for Message_t 
    bool recieve(Message_t&  destination ,  Mode mode =  Mode::next  ){
        if ( answerBuffer.empty() ) return false ;

        if ( mode == Mode::newest ){
            if ( lastRead == answerBuffer.begin() ) return false ;
            destination = answerBuffer.back() ;  
            return true ;
        } 
        destination = *lastRead++ ; 
        return true; 

    }
};
#include "SynchEsp.cpp"
