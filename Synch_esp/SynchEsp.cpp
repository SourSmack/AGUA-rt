/* esp / FreeRTOS implementation of EspUart - all platform dependencies live here. */
#include <type_traits>
#include <cstring>
#include <limits>
#include <atomic>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "driver/uart.h"

#include "Courier.hpp"   /* Courier + DefaultCourierBehaviourBundle (esp/freertos) */
#include "Mutex.hpp"     /* FreeRTOSMutex (esp/freertos) - Platform::Mutex */


namespace Sync {

    /*-----------------------------------------------------------*/

    /**
     * Default Transport: reads the received bytes straight into the pending message. Where a
     * message ends is decided by Message_t ( terminator or capacity ).
     *
     * One call handles one UART event and waits for it at most 100 ms, so stop and pause requests
     * are checked often.
     *
     * @return true if nothing went wrong ( bytes received, no event, another event ). false on a
     *   transfer failure: driver overflow or read error.
     */
    struct DefaultTransport {

        template< class Self >
        bool operator()( Self& instance ) ;
    };

    /**
     * Default Config: configures the UART for DefaultTransport. The event queue is created and
     * owned by the UART driver, only its handle is kept here.
     */
    class DefaultUartConfig {
    private:
        uart_config_t uartParameters ;
        uart_port_t uartNum ;
        int rxPin ;
        int txPin ;
        QueueHandle_t uartEvents { nullptr } ;   /* created by uart_driver_install() in configure() */

    public:
        static constexpr int rxBufferSize { 1024 } ;
        static constexpr int eventQueueSize { 20 } ;

        /**
         * Stores the configuration. The UART isn't touched until configure().
         *
         * @param p_uartParameters UART parameters.
         * @param p_uartNum UART port.
         * @param p_rxPin Receive pin.
         * @param p_txPin Transmit pin.
         */
        DefaultUartConfig( uart_config_t p_uartParameters , uart_port_t p_uartNum , int p_rxPin , int p_txPin ) ;

        /**
         * Sets the parameters and pins, then installs the driver, which creates the event queue.
         * EspUart calls it in listen() until it succeeds once.
         *
         * @return true if every step succeeded.
         */
        bool configure() ;

        /**
         * Returns the UART event queue.
         *
         * @return Copy of the handle, nullptr until configure() succeeds.
         */
        QueueHandle_t eventQueue() const ;

        /**
         * Drops the bytes received by the driver and the events in its queue. Must be called after
         * configure().
         */
        void discardInput() ;
    };

    /*-----------------------------------------------------------*/

    /**
     * Default Platform bundle of EspUart: FreeRTOS task, event group, queue and mutex, with the
     * ESP UART types. Swap one type by deriving.
     *
     * Example usage:
     * @code{c}
     * struct MyPlatform : Sync::DefaultPlatformBundle { using Mutex = MyMutex ; } ;
     * @endcode
     */
    struct DefaultPlatformBundle : DefaultMissionPlatformBundle {
        using uartConfig_t = uart_config_t ;
        using port_t       = uart_port_t ;
        using EventQueue   = QueueHandle_t ;
        using Mutex        = FreeRTOSMutex ;
    } ;

    /**
     * Default Behaviour bundle of EspUart: the default event layouts of Courier, DefaultTransport
     * and DefaultUartConfig.
     */
    struct DefaultBehaviourBundle : DefaultCourierBehaviourBundle {
        using Transport = DefaultTransport ;
        using Config    = DefaultUartConfig ;
    } ;

    /*-----------------------------------------------------------*/

    /* EspUart */

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Behaviour
    >
    EspUart< Message_t , AnswerBuffSize , Platform , Behaviour >::EspUart(
        uartConfig_t p_uartCfg,
        port_t p_uartNum,
        int p_rxPin,
        int p_txPin )
        : uartCfg( p_uartCfg , p_uartNum , p_rxPin , p_txPin ) ,
          uartNum( p_uartNum )
    {}

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Behaviour
    >
    bool EspUart< Message_t , AnswerBuffSize , Platform , Behaviour >::listen() {
        /* Configure once - a second uart_driver_install() on the same port would fail. */
        if ( !configured ) {
            if ( !uartCfg.configure() ) return false ;
            uartEvents = uartCfg.eventQueue() ;
            configured = true ;
        }
        verifyCourier() ;
        return answerCourier.startTransfer() ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Behaviour
    >
    bool EspUart< Message_t , AnswerBuffSize , Platform , Behaviour >::stopListening() {
        return answerCourier.stopTransfer() ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Behaviour
    >
    void EspUart< Message_t , AnswerBuffSize , Platform , Behaviour >::setMessageStoredCallback( void (*callback)( void* ) , void * arg ) {
        storedArg = arg ;
        storedCallback = callback ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Behaviour
    >
    void EspUart< Message_t , AnswerBuffSize , Platform , Behaviour >::verifyCourier() {
        /* Only this event: taking all of them would clear the user's bits too. */
        if ( !answerCourier.takeTransferEvents( fromExecutionEvent::transferExhaustion ) ) return ;

        /* The task sleeps ( or was stopped ) , so nothing else uses the UART and the pending message. */
        uartCfg.discardInput() ;
        transportAccess().discardPendingMessage() ;
        answerCourier.resumeTransfer() ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Behaviour
    >
    EspUart< Message_t , AnswerBuffSize , Platform , Behaviour >::TransportAccess::TransportAccess( EspUart &p_owner )
        : owner( p_owner ) {}

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Behaviour
    >
    typename EspUart< Message_t , AnswerBuffSize , Platform , Behaviour >::port_t EspUart< Message_t , AnswerBuffSize , Platform , Behaviour >::TransportAccess::uartPort() const {
        return owner.uartNum ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Behaviour
    >
    typename EspUart< Message_t , AnswerBuffSize , Platform , Behaviour >::eventQueue_t EspUart< Message_t , AnswerBuffSize , Platform , Behaviour >::TransportAccess::uartEvents() const {
        return owner.uartEvents ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Behaviour
    >
    typename Message_t::Ptr &EspUart< Message_t , AnswerBuffSize , Platform , Behaviour >::TransportAccess::pendingEntry() {
        /* only the transfer task writes into / switches the pending entry */
        return owner.rxPendingEntry ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Behaviour
    >
    void EspUart< Message_t , AnswerBuffSize , Platform , Behaviour >::TransportAccess::finishPendingMessage() {
        owner.lock.lock() ;

        /* finished - stays in its entry , now visible to receive() / receivePtr() */
        Message_t &finishedMessage = *owner.rxPendingEntry ;
        const std::size_t finishedIdx = static_cast< std::size_t >( &finishedMessage - owner.rxBuffer.data() ) ;
        finishedMessage.markUnread() ;
        owner.rxNewestEntryIdx = finishedIdx ;
        if ( owner.rxNextReadEntryIdx == rxBufferSize ) owner.rxNextReadEntryIdx = finishedIdx ;

        /* every other entry held by Message_t::Ptr: no pending entry , the finished message stays readable */
        if ( !takePendingEntry( finishedIdx ) ) owner.rxPendingEntry.giveBack() ;

        owner.lock.unlock() ;

        /* outside the lock - the callback may call receive() / receivePtr() */
        if ( owner.storedCallback != nullptr ) owner.storedCallback( owner.storedArg ) ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Behaviour
    >
    bool EspUart< Message_t , AnswerBuffSize , Platform , Behaviour >::TransportAccess::resumePendingMessage() {
        owner.lock.lock() ;
        /* pendingEntry() is empty only after finishPendingMessage() - rxNewestEntryIdx is set ; the oldest one comes after it */
        const bool taken = takePendingEntry( owner.rxNewestEntryIdx ) ;
        if ( !taken ) ++owner.lostMessages ;
        owner.lock.unlock() ;
        return taken ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Behaviour
    >
    void EspUart< Message_t , AnswerBuffSize , Platform , Behaviour >::TransportAccess::discardPendingMessage() {
        /* only the transfer task touches the pending entry ( verifyCourier() only while it sleeps ) - no lock needed */
        if ( owner.rxPendingEntry ) owner.rxPendingEntry->clearContent() ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Behaviour
    >
    bool EspUart< Message_t , AnswerBuffSize , Platform , Behaviour >::TransportAccess::takePendingEntry( std::size_t after ) {
        /* ring order: after + 1 , wrapping to 0 - entries held by Message_t::Ptr (the user's or rxPendingEntry) are skipped */
        for ( std::size_t step { 1 } ; step < rxBufferSize ; ++step ) {
            const std::size_t i = ( after + step ) % rxBufferSize ;
            Message_t &entry = owner.rxBuffer[ i ] ;
            if ( entry.isPointerReceived() ) continue ;

            if ( i == owner.rxNextReadEntryIdx ) owner.advanceNextRead() ;   /* the oldest unread one is overwritten */
            entry.clearContent() ;
            owner.rxPendingEntry = typename Message_t::Ptr { &entry } ;   /* the previous one is given back */
            return true ;
        }
        return false ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Behaviour
    >
    typename EspUart< Message_t , AnswerBuffSize , Platform , Behaviour >::TransportAccess EspUart< Message_t , AnswerBuffSize , Platform , Behaviour >::transportAccess() {
        return TransportAccess { *this } ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Behaviour
    >
    void EspUart< Message_t , AnswerBuffSize , Platform , Behaviour >::advanceNextRead() {
        if ( rxNextReadEntryIdx == rxBufferSize ) return ;
        /* unread messages lie between rxNextReadEntryIdx and rxNewestEntryIdx in ring order (writing order) ;
         * read ones in between (held by Message_t::Ptr , read as newest) are skipped */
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
        class Behaviour
    >
    template< typename EspUart< Message_t , AnswerBuffSize , Platform , Behaviour >::ReceiveMode mode >
    bool EspUart< Message_t , AnswerBuffSize , Platform , Behaviour >::receive( Message_t &destination ) {
        lock.lock() ;
        const std::size_t i = ( mode == ReceiveMode::next ) ? rxNextReadEntryIdx : rxNewestEntryIdx ;
        const bool found = ( i != rxBufferSize ) ;
        if ( found ) {
            destination = rxBuffer[ i ] ;
            destination.giveBack() ;   /* a copy isn't the received message */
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
        class Behaviour
    >
    template< typename EspUart< Message_t , AnswerBuffSize , Platform , Behaviour >::ReceiveMode mode >
    typename Message_t::Ptr EspUart< Message_t , AnswerBuffSize , Platform , Behaviour >::receivePtr() {
        lock.lock() ;
        std::size_t i = ( mode == ReceiveMode::next ) ? rxNextReadEntryIdx : rxNewestEntryIdx ;
        /* the oldest unread one is never held ( a Message_t::Ptr marks it read ) ; the newest may be */
        if ( i != rxBufferSize && rxBuffer[ i ].isPointerReceived() ) i = rxBufferSize ;
        if ( i == rxBufferSize ) {
            lock.unlock() ;
            return {} ;
        }
        typename Message_t::Ptr received { &rxBuffer[ i ] } ;   /* held until given back */
        rxBuffer[ i ].markRead() ;
        if ( i == rxNextReadEntryIdx ) advanceNextRead() ;
        lock.unlock() ;
        return received ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Behaviour
    >
    std::uint32_t EspUart< Message_t , AnswerBuffSize , Platform , Behaviour >::countLostMessages() {
        lock.lock() ;
        const std::uint32_t lost = lostMessages ;
        lock.unlock() ;
        return lost ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform,
        class Behaviour
    >
    typename EspUart< Message_t , AnswerBuffSize , Platform , Behaviour >::Courier_t::eventGroup_t &EspUart< Message_t , AnswerBuffSize , Platform , Behaviour >::eventGroup() {
        return answerCourier.eventGroup() ;
    }

    /*-----------------------------------------------------------*/

    /* DefaultUartConfig */

    inline DefaultUartConfig::DefaultUartConfig( uart_config_t p_uartParameters , uart_port_t p_uartNum , int p_rxPin , int p_txPin )
        : uartParameters( p_uartParameters ) ,
          uartNum( p_uartNum ) ,
          rxPin( p_rxPin ) ,
          txPin( p_txPin )
    {}

    inline QueueHandle_t DefaultUartConfig::eventQueue() const {
        return uartEvents ;
    }

    inline void DefaultUartConfig::discardInput() {
        uart_flush_input( uartNum ) ;
        xQueueReset( uartEvents ) ;
    }

    inline bool DefaultUartConfig::configure() {
        if ( uart_param_config( uartNum , &uartParameters ) != ESP_OK ) return false ;
        if ( uart_set_pin( uartNum , txPin , rxPin , UART_PIN_NO_CHANGE , UART_PIN_NO_CHANGE ) != ESP_OK ) return false ;
        if ( uart_driver_install( uartNum , rxBufferSize , 0 , eventQueueSize , &uartEvents , 0 ) != ESP_OK ) return false ;
        if ( uartEvents == nullptr ) return false ;

        return true ;
    }

    /*-----------------------------------------------------------*/

    /* DefaultTransport
     *
     * One call = one UART event. Courier calls it in a loop, so it never blocks for long
     * (stop/pause requests are checked between calls).
     * true  - nothing wrong (frames received , timeout , other event)
     * false - transfer failure (driver overflow , read error) -> Courier reports transferExhaustion */

    template< class Self >
    bool DefaultTransport::operator()( Self& instance ) {
        auto access = instance.transportAccess() ;
        uart_event_t event;

        if ( xQueueReceive( access.uartEvents() , &event , pdMS_TO_TICKS( 100 ) ) != pdPASS )
            return true ;

        switch ( event.type ) {
            case UART_DATA : {
                /* bytes are read straight into the pending rxBuffer entry - no intermediate buffer */
                std::size_t left { event.size } ;
                while ( left > 0 ) {
                    auto &message = access.pendingEntry() ;              /* Message_t::Ptr */
                    if ( !message && !access.resumePendingMessage() ) {
                        uart_flush_input( access.uartPort() ) ;          /* every entry held - nowhere to write , bytes are dropped */
                        return true ;
                    }
                    const etl::span< std::byte > space = message->writableSpace() ;
                    std::size_t want = ( left < space.size() ) ? left : space.size() ;
                    if constexpr ( std::remove_reference_t< decltype( *message ) >::terminator != Agua::noTerminator )
                        want = 1 ;                                       /* one byte at a time - never past the terminator */
                    const int readLen = uart_read_bytes( access.uartPort() , space.data() , want , pdMS_TO_TICKS( 100 ) ) ;
                    if ( readLen < 0 ) return false ;
                    if ( readLen == 0 ) break ;
                    left -= static_cast< std::size_t >( readLen ) ;

                    message->addWrittenBytes( static_cast< std::uint16_t >( readLen ) ) ;
                    if ( message->isMessageComplete() ) access.finishPendingMessage() ;
                }
                return true ;
            }

            case UART_FIFO_OVF :
            case UART_BUFFER_FULL :
                /* bytes were lost - the pending message is broken */
                uart_flush_input( access.uartPort() ) ;
                xQueueReset( access.uartEvents() ) ;
                access.discardPendingMessage() ;
                return false ;

            default :
                return true ;
        }
    }

}
