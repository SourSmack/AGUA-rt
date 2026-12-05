#pragma once

#include <cstdint>
#include <etl/string.h>
#include <etl/circular_buffer.h>
#include <etl/circular_iterator.h>
#include "driver/uart.h"

#include "Mission.hpp"
#include "Courier.hpp"
#include "baseUart.hpp"


namespace synch { 

    namespace detail {
        inline constexpr auto updateLastRead = []( auto& instance )-> bool {
            // code 
        };

        struct None{};
        inline  constexpr None none{} ;

        template< auto& Fn , class Self >
        inline constexpr bool (*fnptr())(Self&){
            if constexpr ( std::is_same_v< std::decay_t<decltype(Fn)> ,  None> ) return nullptr ; 
            else return static_cast<bool(*)(Self&)>  (Fn ) ; // specializing generic-lambda  
            
        }
    }

    template< class Mission_t , 
              auto& Transport , 
              auto& DestinationAvailable  =  detail::none , 
              auto& SourceAvailable = detail::updateLastRead >
    struct BindCourier{
        template< class Self >
        using Courier = ::Courier< Mission_t , 
                                   Self , 
                                   detail::fnptr<Transport , Self>() , 
                                   detail::fnptr<DestinationAvailable , Self>() , 
                                   detail::fnptr<SourceAvailable , Self>()   > ;
    };

    template<
        class Message_t,
        size_t AnswerBuffSize,
        class Recipe 
    >
    class SynchEsp : public  Uart<SynchEsp<Message_t, AnswerBuffSize,   Recipe >> {
    private:
        using Courier_t =  typename Recipe::template Courier< SynchEsp > ; 

        uart_config_t uartCfg;
        uart_port_t uartNum;
        int rxPin{ 0 };
        int txPin{ 0 };

        Courier_t answerCourier;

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
}
#include "SynchEsp.cpp"
