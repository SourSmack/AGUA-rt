#pragma once

#include <cstdint>
#include <cstddef>
#include <concepts>
#include <type_traits>
#include <span>
#include <array>

#include "baseUart.hpp"



namespace synch {

    // ---------------------------------------------------------------- messages
    //
    // UART frames (1 byte each) are written by the transport directly into the message's memory -
    // no intermediate buffer , no extra copy. A message ends when:
    //   - the chosen Terminator byte arrives (hasTerminator() == true , the terminator is not stored) , or
    //   - its capacity is full without a terminator (hasTerminator() == false).

    // One UART frame (5..8 data bits).
    using UartFrame = std::uint8_t ;

    // Terminator value for fixed-size messages (only "capacity full" ends them).
    inline constexpr int noTerminator = -1 ;

    // Payload T of a Message:
    //   - trivially copyable T: frames go straight into its object representation (capacity = sizeof(T)) ;
    //   - any other T must give the frames direct access to its memory:
    //       std::span< std::byte > directMemory()  - writable memory the frames are copied into (its size = capacity).
    //     The number of received bytes is kept by Message ( writtenBytes() ) , not by T.
    template< class T >
    concept DirectlyWritable = requires( T t ) {
        { t.directMemory() } -> std::same_as< std::span< std::byte > > ;
    } ;

    // Declared here so Message can let it manage its state (flags , reset are private).
    template< class Message_t , std::size_t AnswerBuffSize , class Platform >
    class SynchEsp ;

    template< class T , int Terminator = noTerminator >
    class Message {
        static_assert( std::default_initializable< T > , "Message<T>: T must be default-constructible" ) ;
        static_assert( std::is_trivially_copyable_v< T > || DirectlyWritable< T > ,
                       "Message<T>: T is not trivially copyable - give it `std::span<std::byte> directMemory()` "
                       "returning the writable memory the UART frames are copied into" ) ;
        static_assert( Terminator == noTerminator || ( Terminator >= 0 && Terminator <= 0xFF ) ,
                       "Message: Terminator must be a byte value or noTerminator" ) ;

        // the only code that writes frames into a Message (and acknowledges them)
        template< class , std::size_t , class > friend class SynchEsp ;

    private:
        // uint8_t when the capacity is known at compile time and fits 255 bytes , uint16_t otherwise
        static constexpr bool smallCounter = std::is_trivially_copyable_v< T > && sizeof( T ) <= 0xFF ;
        using Counter = std::conditional_t< smallCounter , std::uint8_t , std::uint16_t > ;

        // state of the message: how many bytes are written , how it ended , who holds it
        struct StateFlags {
            Counter writtenBytes { 0 } ;   // bytes already written (terminator excluded)
            std::uint8_t flags { 0 } ;     // the bits below
            static constexpr std::uint8_t terminated      { 1 << 0 } ;   // ended by the Terminator byte
            static constexpr std::uint8_t pointerReceived { 1 << 1 } ;   // held by a MessagePtr
            static constexpr std::uint8_t unread          { 1 << 2 } ;   // finished , not read yet ( ReceiveMode::next )
        } ;

        T payload {} ;
        StateFlags stateFlags {} ;

        std::uint16_t capacity() const ;

        // ---- SynchEsp only
        // receivePtr() handed this message out - its rxBuffer entry isn't overwritten until free()
        void markPointerReceived() ;
        void clearPointerReceived() ;
        // finished and not read yet ( ReceiveMode::next )
        void markUnread() ;
        void markRead() ;
        bool isUnread() const ;
        // empties the message (keeps the pointer-received flag)
        void reset() ;

    public:
        static constexpr std::uint16_t maxBytes { static_cast< Counter >( -1 ) } ;   // 255 or 65535 bytes
        static constexpr int terminator { Terminator } ;

        // Where the next bytes go - the transport writes here directly (empty when the message is complete).
        std::span< std::byte > freeSpace() ;
        // `n` bytes were written at freeSpace() - adds them to writtenBytes().
        // Stops at the Terminator: returns how many of them belong to this message (0 - already complete).
        std::uint16_t addWrittenBytes( std::uint16_t n ) ;

        const T &value() const ;
        std::uint16_t writtenBytes() const ;
        bool hasTerminator() const ;
        bool isMessageComplete() const ;

        // true - handed out by receivePtr() and not freed yet (SynchEsp won't overwrite it)
        bool isPointerReceived() const ;
        // Gives a message got from receivePtr() back - its rxBuffer entry may be reused (normally called by MessagePtr).
        void free() ;

        // Message received by pointer ( SynchEsp::receivePtr() ) - read in place , no copy.
        // Leaving scope gives it back ( free() ) - its rxBuffer entry may be reused.
        // Move-only ; must not outlive the SynchEsp it came from.
        class MessagePtr {
        private:
            Message *message { nullptr } ;

        public:
            MessagePtr() = default ;                       // no message
            explicit MessagePtr( Message *p_message ) ;    // holds it ( isPointerReceived() )
            ~MessagePtr() ;                                // free()
            MessagePtr( MessagePtr &&other ) noexcept ;
            MessagePtr &operator=( MessagePtr &&other ) noexcept ;
            MessagePtr( const MessagePtr & ) = delete ;
            MessagePtr &operator=( const MessagePtr & ) = delete ;

            explicit operator bool() const ;               // false - there was no message
            Message &operator*() const ;
            Message *operator->() const ;

            // gives the message back earlier (calling it again / the destructor does nothing)
            void free() ;
        } ;
    };

    template< class M >
    struct isMessage : std::false_type {} ;
    template< class T , int Terminator >
    struct isMessage< Message< T , Terminator > > : std::true_type {} ;

    // SynchEsp's Message_t: a synch::Message< T , Terminator >.
    template< class M >
    concept SynchMessage = isMessage< M >::value && std::semiregular< M > ;


    // ---------------------------------------------------------------- platform
    //
    // Everything platform-specific comes in through one type, provided by the implementation
    // (e.g. synch::EspPlatform in esp SynchEsp.cpp):
    //   uartConfig_t , port_t , eventQueue_t - UART configuration , port number , UART event queue handle
    //   Mutex        - default-constructible , lock() / unlock()
    //   Config       - functor type: template<class Self> bool operator()( Self& ) - configures the UART ,
    //                  created on use ( Config{}( *this ) )
    //   Recipe::Courier - recipe for the Courier: Transport_t (functor type: template<class Self> bool operator()( Self& )) and
    //                  template<class Self> using Bind = <Courier running Transport_t on Self>
    template< class P >
    concept SynchPlatform = requires {
        typename P::uartConfig_t ;
        typename P::port_t ;
        typename P::eventQueue_t ;
        typename P::Mutex ;
        typename P::Config ;
        typename P::Recipe::Courier ;
        typename P::Recipe::Courier::Transport_t ;
    } ;


    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform
    >
    class SynchEsp : public  Uart<SynchEsp<Message_t, AnswerBuffSize, Platform>> {
        static_assert( SynchMessage< Message_t > , "SynchEsp: Message_t must be a synch::Message< T , Terminator >" ) ;
        static_assert( SynchPlatform< Platform > , "SynchEsp: Platform must provide uartConfig_t , port_t , eventQueue_t , Mutex , Config , Recipe::Courier" ) ;

    public:
        enum class ReceiveMode : uint8_t {
            next = 0   ,
            newest = 1 << 1  } ;

    private:
        using uartConfig_t = typename Platform::uartConfig_t ;
        using port_t       = typename Platform::port_t ;
        using eventQueue_t = typename Platform::eventQueue_t ;
        using Mutex        = typename Platform::Mutex ;
        using UartConfig   = typename Platform::Config ;
        using CourierRecipe = typename Platform::Recipe::Courier ;
        using Transport    = typename CourierRecipe::Transport_t ;

        // config implementation works directly on the UART fields ( transport - only through TransportAccess )
        friend UartConfig ;

        using Courier_t =  typename CourierRecipe::template Bind< SynchEsp > ;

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
        // The only part of SynchEsp the transport may use - every member is private , only Transport is a friend.
        class TransportAccess {
            friend Transport ;
            friend SynchEsp ;                                  // only SynchEsp creates it

            SynchEsp &owner ;
            explicit TransportAccess( SynchEsp &p_owner ) ;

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
        SynchEsp(uartConfig_t p_uartCfg,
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
    };
}
#include "SynchEsp.cpp"
