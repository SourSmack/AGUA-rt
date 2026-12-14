#pragma once

#include <cstdint>
#include <cstddef>
#include <concepts>
#include <type_traits>
#include <span>
#include <iterator>
#include <memory>


namespace Sync {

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

    namespace detail {
        // "nothing" for optional parameters (default NonTrivial of a Message , optional Courier hooks)
        struct None{};
    }

    // Payload T of a Message:
    //   - trivially copyable T: frames go straight into its object representation (capacity = sizeof(T)) ;
    //   - any other T needs a NonTrivial functor type (created on use , NonTrivial{} ) giving direct access to its memory:
    //       directMemory( T& )  -> byte iterator (contiguous , std::byte) to the writable memory of T
    //       size( const T& )    -> std::uint16_t - how many bytes there are (= capacity of the message)
    //     The number of received bytes is kept by Message ( writtenBytes() ) , not by T.
    template< class NonTrivial , class T >
    concept DirectMemoryAccess = std::default_initializable< NonTrivial > &&
        requires( const NonTrivial access , T &payload , const T &constPayload ) {
            { access.directMemory( payload ) } -> std::contiguous_iterator ;
            requires std::same_as< std::iter_value_t< decltype( access.directMemory( payload ) ) > , std::byte > ;
            { access.size( constPayload ) } -> std::convertible_to< std::uint16_t > ;
        } ;

    template< class T , int Terminator = noTerminator , class NonTrivial = detail::None >
    class Message {
        // NonTrivial given - used for any T ; detail::None - object representation of a trivially copyable T
        static constexpr bool viaNonTrivial = !std::is_same_v< NonTrivial , detail::None > ;

        static_assert( std::default_initializable< T > , "Message<T>: T must be default-constructible" ) ;
        static_assert( viaNonTrivial || std::is_trivially_copyable_v< T > ,
                       "Message<T>: T is not trivially copyable - give Message a NonTrivial functor: "
                       "directMemory( T& ) -> std::byte iterator , size( const T& ) -> std::uint16_t" ) ;
        static_assert( !viaNonTrivial || DirectMemoryAccess< NonTrivial , T > ,
                       "Message<T , Terminator , NonTrivial>: NonTrivial must be default-constructible with "
                       "directMemory( T& ) -> contiguous std::byte iterator , size( const T& ) -> std::uint16_t" ) ;
        static_assert( Terminator == noTerminator || ( Terminator >= 0 && Terminator <= 0xFF ) ,
                       "Message: Terminator must be a byte value or noTerminator" ) ;

    private:
        // uint8_t when the capacity is known at compile time and fits 255 bytes , uint16_t otherwise
        static constexpr bool smallCounter = !viaNonTrivial && sizeof( T ) <= 0xFF ;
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
        bool isMessageComplete() const ;

        // ---- state flags (changed atomically: EspUart changes them under its lock , the user's free() doesn't take it)
        // ended by the Terminator byte
        void markTerminated() ;
        bool hasTerminator() const ;
        // held by a MessagePtr - its rxBuffer entry isn't overwritten until free()
        void markPointerReceived() ;
        // true - handed out by receivePtr() and not freed yet (EspUart won't overwrite it)
        bool isPointerReceived() const ;
        // Gives a message got from receivePtr() back - its rxBuffer entry may be reused (normally called by MessagePtr).
        void free() ;
        // finished and not read yet ( EspUart ReceiveMode::next )
        void markUnread() ;
        void markRead() ;
        bool isUnread() const ;
        // empties the message: payload , written bytes , terminated / unread (a held message stays held)
        void reset() ;

        // Message received by pointer ( EspUart::receivePtr() ) - read in place , no copy.
        // Leaving scope gives it back ( free() ) - its rxBuffer entry may be reused.
        // Move-only ; must not outlive the EspUart it came from.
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
    template< class T , int Terminator , class NonTrivial >
    struct isMessage< Message< T , Terminator , NonTrivial > > : std::true_type {} ;

    // EspUart's Message_t: a Sync::Message< T , Terminator , NonTrivial >.
    template< class M >
    concept SynchMessage = isMessage< M >::value && std::semiregular< M > ;
}
#include "Message.cpp"
