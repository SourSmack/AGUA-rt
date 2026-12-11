// esp / FreeRTOS implementation of SynchEsp - all platform dependencies live here.
#include <type_traits>
#include <cstring>
#include <limits>
#include <atomic>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
#include "driver/uart.h"

#include "Courier.hpp"   // Courier + CourierMission (esp/freertos)


namespace synch {

    // ---------------------------------------------------------------- Message

    template< class T , int Terminator >
    std::uint16_t Message< T , Terminator >::capacity() const {
        if constexpr ( std::is_trivially_copyable_v< T > ) {
            static_assert( sizeof( T ) <= maxBytes , "Message: sizeof(T) exceeds 65535 bytes" ) ;
            return static_cast< std::uint16_t >( sizeof( T ) ) ;
        } else {
            // directMemory() only exposes memory - const_cast to ask for its size from a const method
            const std::size_t own = const_cast< T& >( payload ).directMemory().size() ;
            return ( own < maxBytes ) ? static_cast< std::uint16_t >( own ) : maxBytes ;
        }
    }

    template< class T , int Terminator >
    std::span< std::byte > Message< T , Terminator >::freeSpace() {
        std::byte *start ;
        if constexpr ( std::is_trivially_copyable_v< T > )
            start = reinterpret_cast< std::byte* >( &payload ) ;   // object representation - legal for trivially copyable T
        else
            start = payload.directMemory().data() ;
        return { start + writtenBytes() , static_cast< std::size_t >( capacity() - writtenBytes() ) } ;
    }

    template< class T , int Terminator >
    const T &Message< T , Terminator >::value() const {
        return payload ;
    }

    template< class T , int Terminator >
    std::uint16_t Message< T , Terminator >::writtenBytes() const {
        return stateFlags.writtenBytes ;
    }

    template< class T , int Terminator >
    bool Message< T , Terminator >::hasTerminator() const {
        return ( stateFlags.flags & StateFlags::terminated ) != 0 ;
    }

    template< class T , int Terminator >
    bool Message< T , Terminator >::isMessageComplete() const {
        return hasTerminator() || writtenBytes() == capacity() ;
    }

    template< class T , int Terminator >
    std::uint16_t Message< T , Terminator >::addWrittenBytes( std::uint16_t n ) {
        if ( isMessageComplete() ) return 0 ;
        const std::uint16_t room = static_cast< std::uint16_t >( capacity() - writtenBytes() ) ;
        if ( n > room ) n = room ;

        if constexpr ( Terminator != noTerminator ) {
            const std::byte *frames = freeSpace().data() ;
            for ( std::uint16_t i { 0 } ; i < n ; ++i ) {
                if ( frames[ i ] == static_cast< std::byte >( Terminator ) ) {
                    stateFlags.writtenBytes = static_cast< Counter >( writtenBytes() + i ) ;
                    std::atomic_ref< std::uint8_t >( stateFlags.flags ).fetch_or( StateFlags::terminated ) ;
                    return static_cast< std::uint16_t >( i + 1 ) ;   // terminator consumed , not stored
                }
            }
        }

        stateFlags.writtenBytes = static_cast< Counter >( writtenBytes() + n ) ;
        return n ;
    }

    template< class T , int Terminator >
    void Message< T , Terminator >::reset() {
        payload = T{} ;
        stateFlags.writtenBytes = 0 ;
        // keeps the pointer-received flag - only free() gives a received message back
        std::atomic_ref< std::uint8_t >( stateFlags.flags ).fetch_and( StateFlags::pointerReceived ) ;
    }

    // Flags are changed atomically: SynchEsp changes them under its lock , but the user's free() doesn't
    // take that lock. Message stays copyable.

    template< class T , int Terminator >
    bool Message< T , Terminator >::isPointerReceived() const {
        const std::uint8_t flags = std::atomic_ref< std::uint8_t >( const_cast< std::uint8_t& >( stateFlags.flags ) ).load() ;
        return ( flags & StateFlags::pointerReceived ) != 0 ;
    }

    template< class T , int Terminator >
    void Message< T , Terminator >::free() {
        std::atomic_ref< std::uint8_t >( stateFlags.flags ).fetch_and( static_cast< std::uint8_t >( ~StateFlags::pointerReceived ) ) ;
    }

    template< class T , int Terminator >
    void Message< T , Terminator >::markPointerReceived() {
        std::atomic_ref< std::uint8_t >( stateFlags.flags ).fetch_or( StateFlags::pointerReceived ) ;
    }

    template< class T , int Terminator >
    void Message< T , Terminator >::clearPointerReceived() {
        free() ;
    }

    template< class T , int Terminator >
    void Message< T , Terminator >::markUnread() {
        std::atomic_ref< std::uint8_t >( stateFlags.flags ).fetch_or( StateFlags::unread ) ;
    }

    template< class T , int Terminator >
    void Message< T , Terminator >::markRead() {
        std::atomic_ref< std::uint8_t >( stateFlags.flags ).fetch_and( static_cast< std::uint8_t >( ~StateFlags::unread ) ) ;
    }

    template< class T , int Terminator >
    bool Message< T , Terminator >::isUnread() const {
        const std::uint8_t flags = std::atomic_ref< std::uint8_t >( const_cast< std::uint8_t& >( stateFlags.flags ) ).load() ;
        return ( flags & StateFlags::unread ) != 0 ;
    }

    // ---------------------------------------------------------------- Message::MessagePtr

    template< class T , int Terminator >
    Message< T , Terminator >::MessagePtr::MessagePtr( Message *p_message )
        : message( p_message ) {
        if ( message != nullptr ) message->markPointerReceived() ;
    }

    template< class T , int Terminator >
    Message< T , Terminator >::MessagePtr::~MessagePtr() {
        free() ;
    }

    template< class T , int Terminator >
    Message< T , Terminator >::MessagePtr::MessagePtr( MessagePtr &&other ) noexcept
        : message( other.message ) {
        other.message = nullptr ;
    }

    template< class T , int Terminator >
    typename Message< T , Terminator >::MessagePtr &Message< T , Terminator >::MessagePtr::operator=( MessagePtr &&other ) noexcept {
        if ( this != &other ) {
            free() ;
            message = other.message ;
            other.message = nullptr ;
        }
        return *this ;
    }

    template< class T , int Terminator >
    Message< T , Terminator >::MessagePtr::operator bool() const {
        return message != nullptr ;
    }

    template< class T , int Terminator >
    Message< T , Terminator > &Message< T , Terminator >::MessagePtr::operator*() const {
        return *message ;
    }

    template< class T , int Terminator >
    Message< T , Terminator > *Message< T , Terminator >::MessagePtr::operator->() const {
        return message ;
    }

    template< class T , int Terminator >
    void Message< T , Terminator >::MessagePtr::free() {
        if ( message == nullptr ) return ;
        message->free() ;
        message = nullptr ;
    }

    // ---------------------------------------------------------------- detail

    namespace detail {

        // "no function" for optional Courier hooks
        struct None{};

        // Calls a functor type: Fn is created on use, `Fn{}( self )` - no instance has to exist beforehand.
        template< class Fn , class Self >
        bool call( Self& self ){
            return Fn{}( self ) ;
        }

        // Fn -> bool(*)(Self&) for Courier:
        //   None                        -> nullptr
        //   type with operator()(Self&) -> &call<Fn, Self>
        template< class Fn , class Self >
        constexpr bool (*fnptr())(Self&){
            if constexpr ( std::is_same_v< Fn , None > ) return nullptr ;
            else return &call< Fn , Self > ;
        }
    }

    // ---------------------------------------------------------------- FreeRTOS mutex (Platform::Mutex)

    class FreeRTOSMutex {
    private:
        StaticSemaphore_t buffer {} ;
        SemaphoreHandle_t handle { xSemaphoreCreateMutexStatic( &buffer ) } ;

    public:
        FreeRTOSMutex() = default ;
        ~FreeRTOSMutex() { vSemaphoreDelete( handle ) ; }

        // The handle points into `buffer` - never copy or move.
        FreeRTOSMutex( const FreeRTOSMutex & ) = delete ;
        FreeRTOSMutex &operator=( const FreeRTOSMutex & ) = delete ;

        void lock()   { xSemaphoreTake( handle , portMAX_DELAY ) ; }
        void unlock() { xSemaphoreGive( handle ) ; }
    };

    // ---------------------------------------------------------------- default Config / Transport

    // Reads the received bytes (UART_DATA events) straight into the pending rxBuffer entry ( through TransportAccess );
    // where a message ends is decided by Message_t ( terminator / capacity ).
    struct DefaultTransport {

        template< class Self >
        bool operator()( Self& instance ) ;
    };

    // Configures the UART of `instance` for DefaultTransport: parameters , pins , driver + event queue.
    // Called once, by the first listen(); returns false if any step failed.
    struct DefaultConfig {
        static constexpr int rxBufferSize { 1024 } ;
        static constexpr int eventQueueSize { 20 } ;

        template< class Self >
        bool operator()( Self& instance ) ;
    };

    template<
        class Mission_t = CourierMission ,
        class Transport = DefaultTransport ,
        class DestinationAvailable  =  detail::None ,  // TODO probably delete destination and sourceaailable
        class SourceAvailable = detail::None
    >
    struct DefaultRecipeCourier {
        using Transport_t = Transport ;

        template< class Self >
        using Bind = ::Courier< Mission_t ,
                                Self ,
                                detail::fnptr<Transport , Self>() ,
                                detail::fnptr<DestinationAvailable , Self>() ,
                                detail::fnptr<SourceAvailable , Self>()   > ;
    };

    // ---------------------------------------------------------------- esp platform

    // synch::SynchEsp< Message_t , N , synch::EspPlatform >
    // Own Config / Transport: derive from EspPlatform and override `Config` / `Recipe` ( struct Recipe { using Courier = ... ; } ).
    struct EspPlatform {
        using uartConfig_t = uart_config_t ;
        using port_t       = uart_port_t ;
        using eventQueue_t = QueueHandle_t ;
        using Mutex        = FreeRTOSMutex ;
        using Config       = DefaultConfig ;
        struct Recipe {
            using Courier = DefaultRecipeCourier<> ;
        } ;
    };

    // ---------------------------------------------------------------- SynchEsp

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform
    >
    SynchEsp< Message_t , AnswerBuffSize , Platform >::SynchEsp(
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
        class Platform
    >
    bool SynchEsp< Message_t , AnswerBuffSize , Platform >::listen() {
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
        class Platform
    >
    bool SynchEsp< Message_t , AnswerBuffSize , Platform >::stop() {
        return answerCourier.stopTransfer() ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform
    >
    void SynchEsp< Message_t , AnswerBuffSize , Platform >::setMessageStoredCallback( void (*callback)( void* ) , void * arg ) {
        storedArg = arg ;
        storedCallback = callback ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform
    >
    void SynchEsp< Message_t , AnswerBuffSize , Platform >::verifyCourier() {
        auto result = answerCourier.verifyStatus();
        /*
           check whether a failure happened
         */
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform
    >
    SynchEsp< Message_t , AnswerBuffSize , Platform >::TransportAccess::TransportAccess( SynchEsp &p_owner )
        : owner( p_owner ) {}

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform
    >
    typename SynchEsp< Message_t , AnswerBuffSize , Platform >::port_t SynchEsp< Message_t , AnswerBuffSize , Platform >::TransportAccess::uartPort() const {
        return owner.uartNum ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform
    >
    typename SynchEsp< Message_t , AnswerBuffSize , Platform >::eventQueue_t SynchEsp< Message_t , AnswerBuffSize , Platform >::TransportAccess::uartEvents() const {
        return owner.uartEvents ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform
    >
    typename Message_t::MessagePtr &SynchEsp< Message_t , AnswerBuffSize , Platform >::TransportAccess::pendingEntry() {
        // only the transfer task writes into / switches the pending entry
        return owner.rxPendingEntry ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform
    >
    void SynchEsp< Message_t , AnswerBuffSize , Platform >::TransportAccess::finished() {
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
        class Platform
    >
    bool SynchEsp< Message_t , AnswerBuffSize , Platform >::TransportAccess::resume() {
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
        class Platform
    >
    void SynchEsp< Message_t , AnswerBuffSize , Platform >::TransportAccess::discard() {
        // the pending entry is only touched by the transfer task - no lock needed
        if ( owner.rxPendingEntry ) owner.rxPendingEntry->reset() ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform
    >
    bool SynchEsp< Message_t , AnswerBuffSize , Platform >::TransportAccess::takePendingEntry( std::size_t after ) {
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
        class Platform
    >
    typename SynchEsp< Message_t , AnswerBuffSize , Platform >::TransportAccess SynchEsp< Message_t , AnswerBuffSize , Platform >::transportAccess() {
        return TransportAccess { *this } ;
    }

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform
    >
    void SynchEsp< Message_t , AnswerBuffSize , Platform >::advanceNextRead() {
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
        class Platform
    >
    template< typename SynchEsp< Message_t , AnswerBuffSize , Platform >::ReceiveMode mode >
    bool SynchEsp< Message_t , AnswerBuffSize , Platform >::receive( Message_t &destination ) {
        lock.lock() ;
        const std::size_t i = ( mode == ReceiveMode::next ) ? rxNextReadEntryIdx : rxNewestEntryIdx ;
        const bool found = ( i != rxBufferSize ) ;
        if ( found ) {
            destination = rxBuffer[ i ] ;
            destination.clearPointerReceived() ;   // a copy isn't the received message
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
        class Platform
    >
    template< typename SynchEsp< Message_t , AnswerBuffSize , Platform >::ReceiveMode mode >
    typename Message_t::MessagePtr SynchEsp< Message_t , AnswerBuffSize , Platform >::receivePtr() {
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
        class Platform
    >
    std::uint32_t SynchEsp< Message_t , AnswerBuffSize , Platform >::countLostMessages() {
        lock.lock() ;
        const std::uint32_t lost = lostMessages ;
        lock.unlock() ;
        return lost ;
    }

    // ---------------------------------------------------------------- DefaultConfig

    template< class Self >
    bool DefaultConfig::operator()( Self& instance ) {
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
