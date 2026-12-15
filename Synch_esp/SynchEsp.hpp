#pragma once

#include <cstdint>
#include <cstddef>
#include <concepts>
#include <type_traits>
#include <span>
#include <array>
#include <iterator>
#include <memory>

#include "baseUart.hpp"
#include "Message.hpp"
#include "Courier.hpp"



namespace Sync {


    // ---------------------------------------------------------------- bundles
    //
    // EspUart is built from two bundles. Each has a default ( in the implementation , esp: SynchEsp.cpp ) ,
    // a single type is swapped by deriving from the default , a fully custom one is made with the factory:
    //   struct MyPlatform : Sync::DefaultPlatformBundle { using Config = MyConfig ; } ;
    //   struct MyFunctionality : Sync::DefaultFunctionalityBundle { using Mutex = MyMutex ; } ;
    //   Sync::EspUart< Msg , 32 >                                   - everything default
    //   Sync::EspUart< Msg , 32 , MyPlatform , MyFunctionality >    - own bundles

    // PlatformBundle - UART / OS side:
    //   uartConfig_t , port_t - UART configuration , port number
    //   Config       - functor type: template<class Self> bool operator()( Self& ) - configures the UART ,
    //                  created on use ( Config{}( *this ) )
    template< class P >
    concept SynchPlatform = requires {
        typename P::uartConfig_t ;
        typename P::port_t ;
        typename P::Config ;
    } ;

    // Fully custom PlatformBundle.
    template<
        class UartConfig_t ,
        class Port_t ,
        class Config_t
    >
    struct PlatformBundle {
        using uartConfig_t = UartConfig_t ;
        using port_t       = Port_t ;
        using Config       = Config_t ;
    };

    // FunctionalityBundle - the transfer task , passed on EspUart -> Courier -> Mission ( see CourierBundle ):
    //   TaskHandle , EventGroup , FromCaller , FromExecution - Mission
    //   Transport    - functor type: template<class Self> bool operator()( Self& ) - one transfer step
    //   EventQueue   - UART event queue handle
    //   Mutex        - default-constructible , lock() / unlock()
    template< class F >
    concept SynchFunctionality = CourierBundle< F > && requires {
        typename F::EventQueue ;
        typename F::Mutex ;
    } ;

    // Fully custom FunctionalityBundle.
    template<
        class TaskHandle_t ,
        class EventGroup_t ,
        class FromCaller_t ,
        class FromExecution_t ,
        class Transport_t ,
        class EventQueue_t ,
        class Mutex_t
    >
    struct FunctionalityBundle {
        using TaskHandle    = TaskHandle_t ;
        using EventGroup    = EventGroup_t ;
        using FromCaller    = FromCaller_t ;
        using FromExecution = FromExecution_t ;
        using Transport     = Transport_t ;
        using EventQueue    = EventQueue_t ;
        using Mutex         = Mutex_t ;
    };

    // Defaults - defined by the implementation ( esp: SynchEsp.cpp ).
    struct DefaultPlatformBundle ;
    struct DefaultFunctionalityBundle ;


    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform = DefaultPlatformBundle,
        class Functionality = DefaultFunctionalityBundle
    >
    class EspUart : public  Uart<EspUart<Message_t, AnswerBuffSize, Platform, Functionality>> {
        static_assert( SynchMessage< Message_t > , "EspUart: Message_t must be a Sync::Message< T , Terminator , NonTrivial >" ) ;
        static_assert( SynchPlatform< Platform > , "EspUart: Platform must provide uartConfig_t , port_t , Config" ) ;
        static_assert( SynchFunctionality< Functionality > , "EspUart: Functionality must provide TaskHandle , EventGroup , FromCaller , FromExecution , Transport , EventQueue , Mutex" ) ;

    public:
        enum class ReceiveMode : uint8_t {
            next = 0   ,
            newest = 1 << 1  } ;

    private:
        using uartConfig_t = typename Platform::uartConfig_t ;
        using port_t       = typename Platform::port_t ;
        using eventQueue_t = typename Functionality::EventQueue ;
        using Mutex        = typename Functionality::Mutex ;
        using UartConfig   = typename Platform::Config ;
        using Transport    = typename Functionality::Transport ;

        // config implementation works directly on the UART fields ( transport - only through TransportAccess )
        friend UartConfig ;

        using Courier_t =  ::Courier< Functionality , EspUart > ;

        uartConfig_t uartCfg;
        port_t uartNum;
        int rxPin{ 0 };
        int txPin{ 0 };

        // filled in by UartConfig
        eventQueue_t uartEvents {} ;

        // set by the first successful UartConfig{}( *this ) in listen()
        bool configured { false } ;

        // guards rxBuffer: the transfer task finishes messages , the user's task receives them (copy or pointer)
        Mutex lock {} ;

        // Received messages. Bytes are written straight into the pending entry ; a finished message stays
        // where it is (no copy). Written in ring order ( continuously , overwriting ) , entries held by
        // MessagePtr are skipped. The pending entry is never visible to the user.
        static constexpr std::size_t rxBufferSize { AnswerBuffSize + 1 } ;   // + 1 - pending entry
        std::array< Message_t , rxBufferSize > rxBuffer {} ;
        // being written by the transport ( through TransportAccess ) - never visible to the user
        // (held , so nothing else takes it) ; empty - every entry is held by MessagePtr , received bytes are dropped
        typename Message_t::MessagePtr rxPendingEntry { &rxBuffer[ 0 ] } ;
        std::size_t rxNewestEntryIdx { rxBufferSize } ;     // newest finished message           ( rxBufferSize - none )
        std::size_t rxNextReadEntryIdx { rxBufferSize } ;   // last read + 1 = oldest unread one  ( rxBufferSize - none unread )
        std::uint32_t lostMessages { 0 } ;                  // times received bytes were dropped - rxPendingEntry was empty ( TransportAccess::resume() )

        // optional hook called after every completed message (from the transfer task)
        void (*storedCallback)( void* ) { nullptr } ;
        void * storedArg { nullptr } ;

        // declared last - its task may only run once everything above exists
        Courier_t answerCourier { *this };


        void verifyCourier() ;

        // call under lock: rxNextReadEntryIdx -> next unread one up to rxNewestEntryIdx ( none - rxBufferSize )
        // ( receive side , and TransportAccess when the oldest unread one is overwritten )
        void advanceNextRead() ;

    public:
        // The only part of EspUart the transport may use - every member is private , only Transport is a friend.
        class TransportAccess {
            friend Transport ;
            friend EspUart ;                                  // only EspUart creates it

            EspUart &owner ;
            explicit TransportAccess( EspUart &p_owner ) ;

            port_t uartPort() const ;
            eventQueue_t uartEvents() const ;
            // the message being written - write at pendingEntry()->freeSpace() ; empty - every entry is held
            typename Message_t::MessagePtr &pendingEntry() ;
            // pendingEntry() is complete: makes it visible , takes the next entry (ring order , held skipped) ;
            // none free -> pendingEntry() becomes empty (the finished message stays)
            void finished() ;
            // pendingEntry() is empty: tries again to take a free entry ; false -> ++lostMessages
            bool resume() ;
            // bytes were lost - pendingEntry() (if any) starts over
            void discard() ;

            // under owner.lock: first entry not held after `after` (ring order , `after` excluded) becomes the pending entry
            bool takePendingEntry( std::size_t after ) ;
        } ;

        // Gate for the transport - usable only by Transport (everything in it is private).
        TransportAccess transportAccess() ;

    public:
        EspUart(uartConfig_t p_uartCfg,
                 port_t p_uartNum,
                 int p_rxPin,
                 int p_txPin ) ;

        // First call configures the UART (UartConfig{}( *this )), then starts the transfer task (answerCourier).
        bool listen() ;

        // Stops the transfer task (waits until it finishes) - listen() can start it again.
        bool stop() ;

        // Sets the callback called after every completed message: `callback( arg )` - runs in the transfer task.
        // Set it before listen().
        void setMessageStoredCallback( void (*callback)( void* ) , void * arg ) ;

        // Copy of a message: next unread ( next , marks it read ) or the newest one ( newest ). false - none.
        template< ReceiveMode mode = ReceiveMode::next >
        bool receive( Message_t &destination ) ;

        // The message itself , without copying: stays in the answer buffer and isn't overwritten until
        // it's given back - automatically when the handle leaves scope ( or handle.free() ).
        // Empty handle - none. A message held by another MessagePtr isn't returned again
        // ( newest held - empty handle ) ; after it's given back it can be returned again.
        template< ReceiveMode mode = ReceiveMode::next >
        typename Message_t::MessagePtr receivePtr() ;

        // Times received bytes were dropped because every entry was held by MessagePtr ( not freed ).
        std::uint32_t countLostMessages() ;

        // Event group of the transfer task ( Mission -> Courier -> here ).
        typename Courier_t::eventGroup_t &eventGroup() ;
    };
}
#include "SynchEsp.cpp"
