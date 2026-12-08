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

template <class Message_t, std::size_t AnswerBuffSize, class Recipe>
class SynchEsp;                                            // forward declaration  

    namespace detail {

        struct None{};
        inline  constexpr None none{} ;

        template< auto& Fn , class Self >
        inline constexpr bool (*fnptr())(Self&){
            if constexpr ( std::is_same_v< std::decay_t<decltype(Fn)> ,  None> ) return nullptr ; 
            else return static_cast<bool(*)(Self&)>  (Fn ) ; // specializing generic-lambda  
        }
    }

    template< 
        class Mission_t , 
        const auto& Transport  , 
        const auto& DestinationAvailable  =  detail::none , 
        const auto& SourceAvailable = detail::none 
    >
    struct DefaultRecipeCourier ; /* TODO move to .cpp with Mission_t = TaskHandle_t {
        template< class Self >
        using Bind = ::Courier< Mission_t , 
                                   Self , 
                                   detail::fnptr<Transport , Self>() , 
                                   detail::fnptr<DestinationAvailable , Self>() , 
                                   detail::fnptr<SourceAvailable , Self>()   > ;
    };*/

    struct DefaultConfig {


    }
    // TODO leave declaration , move implementation to .cpp 
    struct DefaultTransport {
        template< class T > 
        bool operator()( T& instance ) {
            using Message_t = std::remove_reference_t<decltype(instance)>::Message_t;
            uart_event_t event;
            Message_t tempData ;

            if ( !instance.uartPatternEvent( &event , portMAX_DELAY ) )
                continue ;

            if (event.type != UART_PATTERN_DET){
                uart_flush_input(instance->uartNum);
                continue;
            }

            int pos = uart_pattern_pop_pos(instance->uartNum);
            if (pos == -1)
                continue;

            if (pos >= static_cast<int>(sizeof(tempData))){
                uart_flush(instance->uartNum);
                continue;
            }

            int readLen = uart_read_bytes(instance->uartNum, tempData, pos + 1, pdMS_TO_TICKS(100));// TODO right custom reader that utilites store()  -> stores directly 
             
            if (readLen >= 0){
                tempData[readLen] = '\0';
            }
// operator* operator+  operator[] 
            instance.store( tempData ) ;

            instance.eventGroup().fromExecutionEvents.setBits( mission::fromExecutionEvents::  );

        }
    }; 


    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class EventQueueHandle , 
        class UartConfig  = DefaultUartCfg, 
        class RecipeCourier = DeafultRecipeCourier    
    >
    class SynchEsp : public  Uart<SynchEsp<Message_t, AnswerBuffSize,   Recipe >> {
    private:
        using Courier_t =  typename RecipeCourier::template Bind< SynchEsp > ; 
        // depending on implementation it takes different set of arguments for operator() 
        using Message_t ;
        UartConfig config{} ;

        uart_config_t uartCfg;
        uart_port_t uartNum;
        int rxPin{ 0 };
        int txPin{ 0 };

        Courier_t answerCourier {};


        using  TAnswerBuffer = etl::circular_buffer<Message_t, AnswerBuffSize> ;
        TAnswerBuffer answerBuffer{};

        TAnswerBuffer::iterator  lastRead  = answerBuffer.begin() ; 


        void verifyCourier(){
            auto result = answerCourier.verifyStatus();
            /* 
               check whether a failure happened
             */
        }

        void store(const Message_t& msg) {
            if (answerBuffer.full() && lastRead == answerBuffer.begin()) {
                ++lastRead;          
            }
            answerBuffer.push(msg);
        }



    public:
        using 
        SynchEsp(uart_config_t p_uartCfg,
                 uart_port_t p_uartNum,
                 int p_rxPin,
                 int p_txPin ) : uartCfg( p_uartCfg ) , 
                                 uartNum( p_uartNum ) ,
                                 rxPin( p_rxPin ) ,
                                 txPin( p_txPin ) ,
                                 config( *this ) {}


        enum class ReceiveMode : uint8_t {
            next = 0   ,
            newest = 1 << 1  } ;

        bool receive(Message_t&  destination ,  ReceiveMode mode =  ReceiveMode::next  ){
            if ( answerBuffer.empty() ) return false ;

            if ( mode == ReceiveMode::newest ){
                destination = answerBuffer.back() ;  
                return true ;
            } 
            destination = *lastRead++ ; 
            return true; 

        }
    };
}
#include "SynchEsp.cpp"
