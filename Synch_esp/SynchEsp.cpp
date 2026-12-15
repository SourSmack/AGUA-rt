// esp / FreeRTOS implementation of EspUart - all platform dependencies live here.
#include <type_traits>
#include <cstring>
#include <limits>
#include <atomic>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "driver/uart.h"

#include "Courier.hpp"   // Courier + DefaultCourierBundle (esp/freertos)
#include "Mutex.hpp"     // FreeRTOSMutex (esp/freertos) - Functionality::Mutex


namespace Sync {

    // ---------------------------------------------------------------- default Config / Transport

    // Reads the received bytes (UART_DATA events) straight into the pending rxBuffer entry ( through TransportAccess );
    // where a message ends is decided by Message_t ( terminator / capacity ).
    struct DefaultTransport {

        template< class Self >
        bool operator()( Self& instance ) ;
    };

    // Configures the UART of `instance` for DefaultTransport: parameters , pins , driver + event queue.
    // Called once, by the first listen(); returns false if any step failed.
    struct DefaultUartConfigFunc {
        static constexpr int rxBufferSize { 1024 } ;
        static constexpr int eventQueueSize { 20 } ;

        template< class Self >
        bool operator()( Self& instance ) ;
    };

    // ---------------------------------------------------------------- default bundles

    // Sync::EspUart< Message_t , N > - DefaultPlatformBundle + DefaultFunctionalityBundle.
    // Swap one type by deriving , e.g. struct MyPlatform : Sync::DefaultPlatformBundle { using Config = MyConfig ; } ;
    struct DefaultPlatformBundle : PlatformBundle< uart_config_t , uart_port_t , DefaultUartConfigFunc > {} ;

    // Courier's default Mission part ( FreeRTOS task + event group , courier event layouts ) + DefaultTransport ,
    // FreeRTOS UART event queue and mutex.
    // Swap one type by deriving , e.g. struct MyFunctionality : Sync::DefaultFunctionalityBundle { using Mutex = MyMutex ; } ;
    struct DefaultFunctionalityBundle : DefaultCourierBundle {
        using Transport  = DefaultTransport ;
        using EventQueue = QueueHandle_t ;
        using Mutex      = FreeRTOSMutex ;
    } ;

    // ---------------------------------------------------------------- EspUart

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Functionality
    >
    EspUart< Message_t , AnswerBuffSize , Platform , Functionality >::EspUart(
        uartConfig_t p_uartCfg,
        port_t p_uartNum,
        int p_rxPin,
        int p_txPin )
        : uartCfg( p_uartCfg ) ,
          uartNum( p_uartNum ) ,
          rxPin( p_rxPin ) ,
          txPin( p_txPin )
    {}

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Functionality
    >
    bool EspUart< Message_t , AnswerBuffSize , Platform , Functionality >::listen() {
        // Configure once - a second uart_driver_install() on the same port would fail.
        if ( !configured ) {
            if ( !UartConfig{}( *this ) ) return false ;
            configured = true ;
        }
        return answerCourier.startTransfer() ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Functionality
    >
    bool EspUart< Message_t , AnswerBuffSize , Platform , Functionality >::stop() {
        return answerCourier.stopTransfer() ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Functionality
    >
    void EspUart< Message_t , AnswerBuffSize , Platform , Functionality >::setMessageStoredCallback( void (*callback)( void* ) , void * arg ) {
        storedArg = arg ;
        storedCallback = callback ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Functionality
    >
    void EspUart< Message_t , AnswerBuffSize , Platform , Functionality >::verifyCourier() {
        auto result = answerCourier.verifyStatus();
        /*
           check whether a failure happened
         */
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Functionality
    >
    EspUart< Message_t , AnswerBuffSize , Platform , Functionality >::TransportAccess::TransportAccess( EspUart &p_owner )
        : owner( p_owner ) {}

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Functionality
    >
    typename EspUart< Message_t , AnswerBuffSize , Platform , Functionality >::port_t EspUart< Message_t , AnswerBuffSize , Platform , Functionality >::TransportAccess::uartPort() const {
        return owner.uartNum ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Functionality
    >
    typename EspUart< Message_t , AnswerBuffSize , Platform , Functionality >::eventQueue_t EspUart< Message_t , AnswerBuffSize , Platform , Functionality >::TransportAccess::uartEvents() const {
        return owner.uartEvents ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Functionality
    >
    typename Message_t::MessagePtr &EspUart< Message_t , AnswerBuffSize , Platform , Functionality >::TransportAccess::pendingEntry() {
        // only the transfer task writes into / switches the pending entry
        return owner.rxPendingEntry ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Functionality
    >
    void EspUart< Message_t , AnswerBuffSize , Platform , Functionality >::TransportAccess::finished() {
        owner.lock.lock() ;

        // finished - stays in its entry , now visible to receive() / receivePtr()
        Message_t &finishedMessage = *owner.rxPendingEntry ;
        const std::size_t finishedIdx = static_cast< std::size_t >( &finishedMessage - owner.rxBuffer.data() ) ;
        finishedMessage.markUnread() ;
        owner.rxNewestEntryIdx = finishedIdx ;
        if ( owner.rxNextReadEntryIdx == rxBufferSize ) owner.rxNextReadEntryIdx = finishedIdx ;

        // every other entry held by MessagePtr: no pending entry , the finished message stays readable
        if ( !takePendingEntry( finishedIdx ) ) owner.rxPendingEntry.free() ;

        owner.lock.unlock() ;

        // outside the lock - the callback may call receive() / receivePtr()
        if ( owner.storedCallback != nullptr ) owner.storedCallback( owner.storedArg ) ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Functionality
    >
    bool EspUart< Message_t , AnswerBuffSize , Platform , Functionality >::TransportAccess::resume() {
        owner.lock.lock() ;
        // pendingEntry() is empty only after finished() - rxNewestEntryIdx is set ; the oldest one comes after it
        const bool taken = takePendingEntry( owner.rxNewestEntryIdx ) ;
        if ( !taken ) ++owner.lostMessages ;
        owner.lock.unlock() ;
        return taken ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Functionality
    >
    void EspUart< Message_t , AnswerBuffSize , Platform , Functionality >::TransportAccess::discard() {
        // the pending entry is only touched by the transfer task - no lock needed
        if ( owner.rxPendingEntry ) owner.rxPendingEntry->reset() ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Functionality
    >
    bool EspUart< Message_t , AnswerBuffSize , Platform , Functionality >::TransportAccess::takePendingEntry( std::size_t after ) {
        // ring order: after + 1 , wrapping to 0 - entries held by MessagePtr (the user's or rxPendingEntry) are skipped
        for ( std::size_t step { 1 } ; step < rxBufferSize ; ++step ) {
            const std::size_t i = ( after + step ) % rxBufferSize ;
            Message_t &entry = owner.rxBuffer[ i ] ;
            if ( entry.isPointerReceived() ) continue ;

            if ( i == owner.rxNextReadEntryIdx ) owner.advanceNextRead() ;   // the oldest unread one is overwritten
            entry.reset() ;
            owner.rxPendingEntry = typename Message_t::MessagePtr { &entry } ;   // the previous one is given back
            return true ;
        }
        return false ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Functionality
    >
    typename EspUart< Message_t , AnswerBuffSize , Platform , Functionality >::TransportAccess EspUart< Message_t , AnswerBuffSize , Platform , Functionality >::transportAccess() {
        return TransportAccess { *this } ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Functionality
    >
    void EspUart< Message_t , AnswerBuffSize , Platform , Functionality >::advanceNextRead() {
        if ( rxNextReadEntryIdx == rxBufferSize ) return ;
        // unread messages lie between rxNextReadEntryIdx and rxNewestEntryIdx in ring order (writing order) ;
        // read ones in between (held by MessagePtr , read as newest) are skipped
        const std::size_t distance = ( rxNewestEntryIdx + rxBufferSize - rxNextReadEntryIdx ) % rxBufferSize ;
        for ( std::size_t step { 1 } ; step <= distance ; ++step ) {
            const std::size_t i = ( rxNextReadEntryIdx + step ) % rxBufferSize ;
            if ( rxBuffer[ i ].isMessageComplete() && rxBuffer[ i ].isUnread() ) {
                rxNextReadEntryIdx = i ;
                return ;
            }
        }
        rxNextReadEntryIdx = rxBufferSize ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Functionality
    >
    template< typename EspUart< Message_t , AnswerBuffSize , Platform , Functionality >::ReceiveMode mode >
    bool EspUart< Message_t , AnswerBuffSize , Platform , Functionality >::receive( Message_t &destination ) {
        lock.lock() ;
        const std::size_t i = ( mode == ReceiveMode::next ) ? rxNextReadEntryIdx : rxNewestEntryIdx ;
        const bool found = ( i != rxBufferSize ) ;
        if ( found ) {
            destination = rxBuffer[ i ] ;
            destination.free() ;   // a copy isn't the received message
            if constexpr ( mode == ReceiveMode::next ) {
                rxBuffer[ i ].markRead() ;
                advanceNextRead() ;
            }
        }
        lock.unlock() ;
        return found ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Functionality
    >
    template< typename EspUart< Message_t , AnswerBuffSize , Platform , Functionality >::ReceiveMode mode >
    typename Message_t::MessagePtr EspUart< Message_t , AnswerBuffSize , Platform , Functionality >::receivePtr() {
        lock.lock() ;
        std::size_t i = ( mode == ReceiveMode::next ) ? rxNextReadEntryIdx : rxNewestEntryIdx ;
        // the oldest unread one is never held ( a MessagePtr marks it read ) ; the newest may be
        if ( i != rxBufferSize && rxBuffer[ i ].isPointerReceived() ) i = rxBufferSize ;
        if ( i == rxBufferSize ) {
            lock.unlock() ;
            return {} ;
        }
        typename Message_t::MessagePtr received { &rxBuffer[ i ] } ;   // held until given back
        rxBuffer[ i ].markRead() ;
        if ( i == rxNextReadEntryIdx ) advanceNextRead() ;
        lock.unlock() ;
        return received ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Functionality
    >
    std::uint32_t EspUart< Message_t , AnswerBuffSize , Platform , Functionality >::countLostMessages() {
        lock.lock() ;
        const std::uint32_t lost = lostMessages ;
        lock.unlock() ;
        return lost ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Functionality
    >
    typename EspUart< Message_t , AnswerBuffSize , Platform , Functionality >::Courier_t::eventGroup_t &EspUart< Message_t , AnswerBuffSize , Platform , Functionality >::eventGroup() {
        return answerCourier.eventGroup() ;
    }

    // ---------------------------------------------------------------- DefaultUartConfigFunc

    template< class Self >
    bool DefaultUartConfigFunc::operator()( Self& instance ) {
        if ( uart_param_config( instance.uartNum , &instance.uartCfg ) != ESP_OK ) return false ;
        if ( uart_set_pin( instance.uartNum , instance.txPin , instance.rxPin , UART_PIN_NO_CHANGE , UART_PIN_NO_CHANGE ) != ESP_OK ) return false ;
        if ( uart_driver_install( instance.uartNum , rxBufferSize , 0 , eventQueueSize , &instance.uartEvents , 0 ) != ESP_OK ) return false ;
        if ( instance.uartEvents == nullptr ) return false ;

        return true ;
    }

    // ---------------------------------------------------------------- DefaultTransport
    //
    // One call = one UART event. Courier calls it in a loop, so it never blocks for long
    // (stop/pause requests are checked between calls).
    // true  - nothing wrong (frames received , timeout , other event)
    // false - transfer failure (driver overflow , read error) -> Courier reports transferExhaustion

    template< class Self >
    bool DefaultTransport::operator()( Self& instance ) {
        auto access = instance.transportAccess() ;
        uart_event_t event;

        if ( xQueueReceive( access.uartEvents() , &event , pdMS_TO_TICKS( 100 ) ) != pdPASS )
            return true ;

        switch ( event.type ) {
            case UART_DATA : {
                // bytes are read straight into the pending rxBuffer entry - no intermediate buffer
                std::size_t left { event.size } ;
                while ( left > 0 ) {
                    auto &message = access.pendingEntry() ;              // MessagePtr
                    if ( !message && !access.resume() ) {
                        uart_flush_input( access.uartPort() ) ;          // every entry held - nowhere to write , bytes are dropped
                        return true ;
                    }
                    const std::span< std::byte > space = message->freeSpace() ;
                    std::size_t want = ( left < space.size() ) ? left : space.size() ;
                    if constexpr ( std::remove_reference_t< decltype( *message ) >::terminator != noTerminator )
                        want = 1 ;                                       // one byte at a time - never past the terminator
                    const int readLen = uart_read_bytes( access.uartPort() , space.data() , want , pdMS_TO_TICKS( 100 ) ) ;
                    if ( readLen < 0 ) return false ;
                    if ( readLen == 0 ) break ;
                    left -= static_cast< std::size_t >( readLen ) ;

                    message->addWrittenBytes( static_cast< std::uint16_t >( readLen ) ) ;
                    if ( message->isMessageComplete() ) access.finished() ;
                }
                return true ;
            }

            case UART_FIFO_OVF :
            case UART_BUFFER_FULL :
                // bytes were lost - the pending message is broken
                uart_flush_input( access.uartPort() ) ;
                xQueueReset( access.uartEvents() ) ;
                access.discard() ;
                return false ;

            default :
                return true ;
        }
    }

}
