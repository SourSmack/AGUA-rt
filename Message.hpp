#pragma once

#include <cstdint>
#include <cstddef>
#include <atomic>
#include <type_traits>
#include <utility>
#include "etl/span.h"


namespace Agua {

    /*-----------------------------------------------------------*/

    /**
     * Terminator value for fixed-size messages: only a full capacity ends them.
     */
    inline constexpr int noTerminator = -1 ;

    namespace detail {
        /* "nothing" for optional parameters (default NonTrivial of a Message) */
        struct None{};
    }

    namespace Concept {
        namespace detail {
            template< class NonTrivial , class T , class = void >
            struct IsDirectMemoryAccess : std::false_type {} ;
            template< class NonTrivial , class T >
            struct IsDirectMemoryAccess< NonTrivial , T , std::void_t<
                    decltype( std::declval< const NonTrivial& >().directMemory( std::declval< T& >() ) ) ,
                    decltype( std::declval< const NonTrivial& >().size( std::declval< const T& >() ) ) > >
                : std::bool_constant<
                    std::is_default_constructible_v< NonTrivial > &&
                    std::is_same_v< decltype( std::declval< const NonTrivial& >().directMemory( std::declval< T& >() ) ) , std::byte* > &&
                    std::is_convertible_v< decltype( std::declval< const NonTrivial& >().size( std::declval< const T& >() ) ) , std::uint16_t > > {} ;
        }

        /**
         * true if NonTrivial gives direct access to the memory of T.
         *
         * A payload T of a Message is either trivially copyable, then bytes go straight into its
         * object representation ( capacity = sizeof( T ) ), or it needs a NonTrivial functor type.
         * NonTrivial is created on use and must be default-constructible with these const methods:
         * - std::byte *directMemory( T& ): writable memory of T.
         * - std::uint16_t size( const T& ): number of bytes there, the capacity of the message.
         *
         * The number of received bytes is kept by Message ( writtenBytes() ), not by T.
         *
         * @param NonTrivial Functor type.
         * @param T Payload type.
         */
        template< class NonTrivial , class T >
        inline constexpr bool DirectMemoryAccess = detail::IsDirectMemoryAccess< NonTrivial , T >::value ;
    }

    /**
     * A received message: the payload, the number of received bytes and the state of the message.
     * It doesn't depend on where the bytes come from.
     *
     * The bytes are written by the receiver directly into the memory of the message, with no
     * intermediate buffer and no extra copy. A message ends when:
     * - the chosen Terminator byte arrives. hasTerminator() returns true and the terminator is not
     *   stored, or
     * - its capacity is full without a terminator. hasTerminator() returns false.
     *
     * @param T Payload type. It must be default-constructible.
     * @param Terminator Byte ending the message, or noTerminator.
     * @param NonTrivial Functor giving access to the memory of T, see Concept::DirectMemoryAccess.
     *   Only needed when T isn't trivially copyable.
     *
     * Example usage:
     * @code{c}
     * struct Line  { char text[ 32 ] ; } ;
     * struct Color { std::uint8_t red , green , blue ; } ;
     *
     * using LineMessage  = Agua::Message< Line , '\n' > ;  // ends with '\n' or after 32 bytes
     * using ColorMessage = Agua::Message< Color > ;        // always 3 bytes
     * @endcode
     */
    template< class T , int Terminator = noTerminator , class NonTrivial = detail::None >
    class Message {
        /* NonTrivial given - used for any T ; detail::None - object representation of a trivially copyable T */
        static constexpr bool viaNonTrivial = !std::is_same_v< NonTrivial , detail::None > ;

        static_assert( std::is_default_constructible_v< T > , "Message<T>: T must be default-constructible" ) ;
        static_assert( viaNonTrivial || std::is_trivially_copyable_v< T > ,
                       "Message<T>: T is not trivially copyable - give Message a NonTrivial functor: "
                       "directMemory( T& ) -> std::byte* , size( const T& ) -> std::uint16_t" ) ;
        static_assert( !viaNonTrivial || Concept::DirectMemoryAccess< NonTrivial , T > ,
                       "Message<T , Terminator , NonTrivial>: NonTrivial must be default-constructible with "
                       "directMemory( T& ) -> std::byte* , size( const T& ) -> std::uint16_t" ) ;
        static_assert( Terminator == noTerminator || ( Terminator >= 0 && Terminator <= 0xFF ) ,
                       "Message: Terminator must be a byte value or noTerminator" ) ;

    private:
        /* uint8_t when the capacity is known at compile time and fits 255 bytes , uint16_t otherwise */
        static constexpr bool smallCounter = !viaNonTrivial && sizeof( T ) <= 0xFF ;
        using Counter = std::conditional_t< smallCounter , std::uint8_t , std::uint16_t > ;

        /* state of the message: how many bytes are written , how it ended , who holds it */
        struct StateFlags {
            Counter writtenBytes { 0 } ;   /* bytes already written (terminator excluded) */
            std::atomic< std::uint8_t > flags { 0 } ;   /* the bits below */
            static constexpr std::uint8_t terminated      { 1 << 0 } ;   /* ended by the Terminator byte */
            static constexpr std::uint8_t pointerReceived { 1 << 1 } ;   /* held by a Ptr */
            static constexpr std::uint8_t unread          { 1 << 2 } ;   /* finished , not read yet ( ReceiveMode::next ) */

            /* std::atomic isn't copyable - copying written out , so Message stays copyable */
            StateFlags() = default ;
            StateFlags( const StateFlags &other ) noexcept ;
            StateFlags &operator=( const StateFlags &other ) noexcept ;
        } ;

        T payload {} ;
        StateFlags stateFlags {} ;

        std::uint16_t capacity() const ;

    public:
        static constexpr std::uint16_t maxBytes { static_cast< Counter >( -1 ) } ;   /* 255 or 65535 bytes */
        static constexpr int terminator { Terminator } ;

        /**
         * Returns the memory for the next bytes. The receiver writes there directly.
         *
         * @return The free part of the payload, empty when the capacity is full.
         */
        etl::span< std::byte > writableSpace() ;

        /**
         * Reports bytes written at writableSpace(), adding them to writtenBytes(). Stops at the
         * Terminator.
         *
         * @param n Number of bytes written.
         *
         * @return How many of them belong to this message, including the terminator. 0 if the
         *   message was already complete.
         */
        std::uint16_t addWrittenBytes( std::uint16_t n ) ;

        /**
         * Returns the payload. Only the first writtenBytes() bytes were received.
         *
         * @return Reference to the payload, valid as long as the message.
         */
        const T &value() const ;

        /**
         * Returns the number of received bytes, without the terminator.
         *
         * @return Number of bytes.
         */
        std::uint16_t writtenBytes() const ;

        /**
         * Checks whether the message ended, by the Terminator or by a full capacity.
         *
         * @return true if no more bytes will be accepted.
         */
        bool isMessageComplete() const ;

        /**
         * Marks the message as ended by the Terminator byte.
         *
         * The state flags below change atomically: the receiver changes them in its own task,
         * the user's giveBack() in another one.
         */
        void markTerminated() ;

        /**
         * Checks how the message ended.
         *
         * @return true if it was ended by the Terminator byte.
         */
        bool hasTerminator() const ;

        /**
         * Marks the message as held by a Ptr. The receiver doesn't overwrite it until
         * giveBack().
         */
        void markPointerReceived() ;

        /**
         * Checks whether the message is held by a Ptr.
         *
         * @return true if it was handed out by receivePtr() and not given back yet.
         */
        bool isPointerReceived() const ;

        /**
         * Gives a message got from receivePtr() back, so its entry may be reused. Normally called
         * by Ptr.
         */
        void giveBack() ;

        /**
         * Marks the message as finished and not read yet.
         */
        void markUnread() ;

        /**
         * Marks the message as read, so ReceiveMode::next won't return it again.
         */
        void markRead() ;

        /**
         * Checks whether the message is waiting to be read.
         *
         * @return true if it is finished and wasn't read yet.
         */
        bool isUnread() const ;

        /**
         * Empties the message: payload, number of bytes, terminated and unread flags. A message
         * held by a Ptr stays held.
         */
        void clearContent() ;

        /**
         * Handle of a message handed out by the receiver ( receivePtr() ). The message is read in place,
         * without a copy.
         *
         * The message is given back when the handle leaves scope, then its entry may be reused.
         * The handle is move-only and must not outlive the receiver it came from.
         *
         * Example usage:
         * @code{c}
         * if ( auto message = receiver.receivePtr() ) {
         *     use( message->value() , message->writtenBytes() ) ;
         * }   // given back here
         * @endcode
         */
        class Ptr {
        private:
            Message *message { nullptr } ;

        public:
            Ptr() = default ;                              /* no message */
            explicit Ptr( Message *p_message ) ;           /* holds it ( isPointerReceived() ) */
            ~Ptr() ;                                       /* giveBack() */
            Ptr( Ptr &&other ) noexcept ;
            Ptr &operator=( Ptr &&other ) noexcept ;
            Ptr( const Ptr & ) = delete ;
            Ptr &operator=( const Ptr & ) = delete ;

            explicit operator bool() const ;               /* false - there was no message */
            Message &operator*() const ;
            Message *operator->() const ;

            /**
             * Gives the message back before the handle leaves scope. The handle becomes empty,
             * calling it again does nothing.
             */
            void giveBack() ;
        } ;
    };

    /**
     * std::true_type if M is an Agua::Message< T , Terminator , NonTrivial >.
     */
    template< class M >
    struct isMessage : std::false_type {} ;
    template< class T , int Terminator , class NonTrivial >
    struct isMessage< Message< T , Terminator , NonTrivial > > : std::true_type {} ;
}
#include "Message.cpp"
