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
        auto& Transport , 
        auto& DestinationAvailable  =  detail::none, 
        auto& SourceAvailable = detail::none 
    >
    struct RecipeCourier{
        template< class Self >
        using Courier = ::Courier< Mission_t , 
                                   Self , 
                                   detail::fnptr<Transport , Self>() , 
                                   detail::fnptr<DestinationAvailable , Self>() , 
                                   detail::fnptr<SourceAvailable , Self>()   > ;
    };

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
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
        
        TAnswerBuffer answerBuffer{};

        TAnswerBuffer::iterator  lastRead  = answerBuffer.begin() ; 


        void verifyCourier(){
            auto result = answerCourier.verifyStatus();
            /* 
               check whether a failure happened


             */
        }

    public:
        void store( const Message_t & msg ){
            if ( answerBuffer.full() && answerBuffer.begin() == lastRead ){
                ++lastRead ;
            }
            answerBuffer.push(msg) ;
        }

        SynchEsp(uart_config_t p_uartCfg,
                 uart_port_t p_uartNum,
                 int p_rxPin,
                 int p_txPin,
                 uint16_t p_messageSize);

        enum class ReceiveMode : uint8_t {
            next = 0   ,
            newest = 1 << 1  } ;

        // should always be patternRecognition for Message_t 
        bool receive(Message_t&  destination ,  ReceiveMode mode =  ReceiveMode::next  ){
            if ( answerBuffer.empty() ) return false ;

            if ( mode == ReceiveMode::newest ){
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

        inline constexpr auto  DefaultTransport = [](  auto& Instance ){
            if constexpr ( 
        };
        inline constexpr bool DefaultCfg(void* arg){
            
        }
    }

    template< 
        class Mission_t , 
        const auto& Transport = DefaultTransport , 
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

    struct DefaultUartCfg ; /*TODO move to .cpp {

    }; */

    // camera.hpp
    // SynchEsp< string , 24 , RecipeCourier< Mission< TaskHandle_t >>> camera ;
    // RecipeCourier< Mission<TaskHandle_t> , [](){ ...  }  > 
    //

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class UartConfig  = DefaultUartCfg, 
        class RecipeCourier = DeafultRecipeCourier    
    >
    class SynchEsp : public  Uart<SynchEsp<Message_t, AnswerBuffSize,   Recipe >> {
    private:
        using Courier_t =  typename RecipeCourier::template Bind< SynchEsp > ; 
        // depending on implementation it takes different set of arguments for operator() 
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
        SynchEsp(uart_config_t p_uartCfg,
                 uart_port_t p_uartNum,
                 int p_rxPin,
                 int p_txPin );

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
