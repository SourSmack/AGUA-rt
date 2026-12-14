// implementation of Sync::Message - platform independent.
#include <atomic>
#include <memory>
#include <span>


namespace Sync {

    // ---------------------------------------------------------------- Message

    template< class T , int Terminator , class NonTrivial >
    std::uint16_t Message< T , Terminator , NonTrivial >::capacity() const {
        if constexpr ( viaNonTrivial ) {
            const std::size_t own = NonTrivial{}.size( payload ) ;
            return ( own < maxBytes ) ? static_cast< std::uint16_t >( own ) : maxBytes ;
        } else {
            static_assert( sizeof( T ) <= maxBytes , "Message: sizeof(T) exceeds 65535 bytes" ) ;
            return static_cast< std::uint16_t >( sizeof( T ) ) ;
        }
    }

    template< class T , int Terminator , class NonTrivial >
    std::span< std::byte > Message< T , Terminator , NonTrivial >::freeSpace() {
        std::byte *start ;
        if constexpr ( viaNonTrivial )
            start = std::to_address( NonTrivial{}.directMemory( payload ) ) ;
        else
            start = reinterpret_cast< std::byte* >( &payload ) ;   // object representation - legal for trivially copyable T
        return { start + writtenBytes() , static_cast< std::size_t >( capacity() - writtenBytes() ) } ;
    }

    template< class T , int Terminator , class NonTrivial >
    const T &Message< T , Terminator , NonTrivial >::value() const {
        return payload ;
    }

    template< class T , int Terminator , class NonTrivial >
    std::uint16_t Message< T , Terminator , NonTrivial >::writtenBytes() const {
        return stateFlags.writtenBytes ;
    }

    template< class T , int Terminator , class NonTrivial >
    bool Message< T , Terminator , NonTrivial >::isMessageComplete() const {
        return hasTerminator() || writtenBytes() == capacity() ;
    }

    template< class T , int Terminator , class NonTrivial >
    std::uint16_t Message< T , Terminator , NonTrivial >::addWrittenBytes( std::uint16_t n ) {
        if ( isMessageComplete() ) return 0 ;
        const std::uint16_t room = static_cast< std::uint16_t >( capacity() - writtenBytes() ) ;
        if ( n > room ) n = room ;

        if constexpr ( Terminator != noTerminator ) {
            const std::byte *frames = freeSpace().data() ;
            for ( std::uint16_t i { 0 } ; i < n ; ++i ) {
                if ( frames[ i ] == static_cast< std::byte >( Terminator ) ) {
                    stateFlags.writtenBytes = static_cast< Counter >( writtenBytes() + i ) ;
                    markTerminated() ;
                    return static_cast< std::uint16_t >( i + 1 ) ;   // terminator consumed , not stored
                }
            }
        }

        stateFlags.writtenBytes = static_cast< Counter >( writtenBytes() + n ) ;
        return n ;
    }

    // ---------------------------------------------------------------- Message: state flags
    //
    // Flags change atomically: EspUart changes them under its lock , but the user's free() doesn't
    // take that lock. Message stays copyable ( atomic_ref , not std::atomic ).

    template< class T , int Terminator , class NonTrivial >
    void Message< T , Terminator , NonTrivial >::markTerminated() {
        std::atomic_ref< std::uint8_t >( stateFlags.flags ).fetch_or( StateFlags::terminated ) ;
    }

    template< class T , int Terminator , class NonTrivial >
    bool Message< T , Terminator , NonTrivial >::hasTerminator() const {
        return ( std::atomic_ref< std::uint8_t >( const_cast< std::uint8_t& >( stateFlags.flags ) ).load() & StateFlags::terminated ) != 0 ;
    }

    template< class T , int Terminator , class NonTrivial >
    void Message< T , Terminator , NonTrivial >::markPointerReceived() {
        std::atomic_ref< std::uint8_t >( stateFlags.flags ).fetch_or( StateFlags::pointerReceived ) ;
    }

    template< class T , int Terminator , class NonTrivial >
    bool Message< T , Terminator , NonTrivial >::isPointerReceived() const {
        return ( std::atomic_ref< std::uint8_t >( const_cast< std::uint8_t& >( stateFlags.flags ) ).load() & StateFlags::pointerReceived ) != 0 ;
    }

    template< class T , int Terminator , class NonTrivial >
    void Message< T , Terminator , NonTrivial >::free() {
        std::atomic_ref< std::uint8_t >( stateFlags.flags ).fetch_and( static_cast< std::uint8_t >( ~StateFlags::pointerReceived ) ) ;
    }

    template< class T , int Terminator , class NonTrivial >
    void Message< T , Terminator , NonTrivial >::markUnread() {
        std::atomic_ref< std::uint8_t >( stateFlags.flags ).fetch_or( StateFlags::unread ) ;
    }

    template< class T , int Terminator , class NonTrivial >
    void Message< T , Terminator , NonTrivial >::markRead() {
        std::atomic_ref< std::uint8_t >( stateFlags.flags ).fetch_and( static_cast< std::uint8_t >( ~StateFlags::unread ) ) ;
    }

    template< class T , int Terminator , class NonTrivial >
    bool Message< T , Terminator , NonTrivial >::isUnread() const {
        return ( std::atomic_ref< std::uint8_t >( const_cast< std::uint8_t& >( stateFlags.flags ) ).load() & StateFlags::unread ) != 0 ;
    }

    template< class T , int Terminator , class NonTrivial >
    void Message< T , Terminator , NonTrivial >::reset() {
        payload = T{} ;
        stateFlags.writtenBytes = 0 ;
        // keeps the pointer-received flag - only free() gives a received message back
        std::atomic_ref< std::uint8_t >( stateFlags.flags ).fetch_and( StateFlags::pointerReceived ) ;
    }

    // ---------------------------------------------------------------- Message::MessagePtr

    template< class T , int Terminator , class NonTrivial >
    Message< T , Terminator , NonTrivial >::MessagePtr::MessagePtr( Message *p_message )
        : message( p_message ) {
        if ( message != nullptr ) message->markPointerReceived() ;
    }

    template< class T , int Terminator , class NonTrivial >
    Message< T , Terminator , NonTrivial >::MessagePtr::~MessagePtr() {
        free() ;
    }

    template< class T , int Terminator , class NonTrivial >
    Message< T , Terminator , NonTrivial >::MessagePtr::MessagePtr( MessagePtr &&other ) noexcept
        : message( other.message ) {
        other.message = nullptr ;
    }

    template< class T , int Terminator , class NonTrivial >
    typename Message< T , Terminator , NonTrivial >::MessagePtr &Message< T , Terminator , NonTrivial >::MessagePtr::operator=( MessagePtr &&other ) noexcept {
        if ( this != &other ) {
            free() ;
            message = other.message ;
            other.message = nullptr ;
        }
        return *this ;
    }

    template< class T , int Terminator , class NonTrivial >
    Message< T , Terminator , NonTrivial >::MessagePtr::operator bool() const {
        return message != nullptr ;
    }

    template< class T , int Terminator , class NonTrivial >
    Message< T , Terminator , NonTrivial > &Message< T , Terminator , NonTrivial >::MessagePtr::operator*() const {
        return *message ;
    }

    template< class T , int Terminator , class NonTrivial >
    Message< T , Terminator , NonTrivial > *Message< T , Terminator , NonTrivial >::MessagePtr::operator->() const {
        return message ;
    }

    template< class T , int Terminator , class NonTrivial >
    void Message< T , Terminator , NonTrivial >::MessagePtr::free() {
        if ( message == nullptr ) return ;
        message->free() ;
        message = nullptr ;
    }
}
