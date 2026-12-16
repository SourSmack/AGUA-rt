/* implementation of Agua::Message - platform independent. */
namespace Agua {

    /*-----------------------------------------------------------*/

    /* Message */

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
    etl::span< std::byte > Message< T , Terminator , NonTrivial >::writableSpace() {
        std::byte *start ;
        if constexpr ( viaNonTrivial )
            start = NonTrivial{}.directMemory( payload ) ;
        else
            start = reinterpret_cast< std::byte* >( &payload ) ;   /* object representation - legal for trivially copyable T */
        return etl::span< std::byte >( start + writtenBytes() , static_cast< std::size_t >( capacity() - writtenBytes() ) ) ;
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
            const std::byte *frames = writableSpace().data() ;
            for ( std::uint16_t i { 0 } ; i < n ; ++i ) {
                if ( frames[ i ] == static_cast< std::byte >( Terminator ) ) {
                    stateFlags.writtenBytes = static_cast< Counter >( writtenBytes() + i ) ;
                    markTerminated() ;
                    return static_cast< std::uint16_t >( i + 1 ) ;   /* terminator consumed , not stored */
                }
            }
        }

        stateFlags.writtenBytes = static_cast< Counter >( writtenBytes() + n ) ;
        return n ;
    }

    /*-----------------------------------------------------------*/

    /* Message: state flags
     *
     * Flags change atomically: the receiver changes them in its own task , the user's giveBack() in another one. */

    template< class T , int Terminator , class NonTrivial >
    Message< T , Terminator , NonTrivial >::StateFlags::StateFlags( const StateFlags &other ) noexcept
        : writtenBytes( other.writtenBytes ) , flags( other.flags.load() ) {}

    template< class T , int Terminator , class NonTrivial >
    typename Message< T , Terminator , NonTrivial >::StateFlags &Message< T , Terminator , NonTrivial >::StateFlags::operator=( const StateFlags &other ) noexcept {
        writtenBytes = other.writtenBytes ;
        flags.store( other.flags.load() ) ;
        return *this ;
    }

    template< class T , int Terminator , class NonTrivial >
    void Message< T , Terminator , NonTrivial >::markTerminated() {
        stateFlags.flags.fetch_or( StateFlags::terminated ) ;
    }

    template< class T , int Terminator , class NonTrivial >
    bool Message< T , Terminator , NonTrivial >::hasTerminator() const {
        return ( stateFlags.flags.load() & StateFlags::terminated ) != 0 ;
    }

    template< class T , int Terminator , class NonTrivial >
    void Message< T , Terminator , NonTrivial >::markPointerReceived() {
        stateFlags.flags.fetch_or( StateFlags::pointerReceived ) ;
    }

    template< class T , int Terminator , class NonTrivial >
    bool Message< T , Terminator , NonTrivial >::isPointerReceived() const {
        return ( stateFlags.flags.load() & StateFlags::pointerReceived ) != 0 ;
    }

    template< class T , int Terminator , class NonTrivial >
    void Message< T , Terminator , NonTrivial >::giveBack() {
        stateFlags.flags.fetch_and( static_cast< std::uint8_t >( ~StateFlags::pointerReceived ) ) ;
    }

    template< class T , int Terminator , class NonTrivial >
    void Message< T , Terminator , NonTrivial >::markUnread() {
        stateFlags.flags.fetch_or( StateFlags::unread ) ;
    }

    template< class T , int Terminator , class NonTrivial >
    void Message< T , Terminator , NonTrivial >::markRead() {
        stateFlags.flags.fetch_and( static_cast< std::uint8_t >( ~StateFlags::unread ) ) ;
    }

    template< class T , int Terminator , class NonTrivial >
    bool Message< T , Terminator , NonTrivial >::isUnread() const {
        return ( stateFlags.flags.load() & StateFlags::unread ) != 0 ;
    }

    template< class T , int Terminator , class NonTrivial >
    void Message< T , Terminator , NonTrivial >::clearContent() {
        payload = T{} ;
        stateFlags.writtenBytes = 0 ;
        /* keeps the pointer-received flag - only giveBack() gives a received message back */
        stateFlags.flags.fetch_and( StateFlags::pointerReceived ) ;
    }

    /*-----------------------------------------------------------*/

    /* Message::Ptr */

    template< class T , int Terminator , class NonTrivial >
    Message< T , Terminator , NonTrivial >::Ptr::Ptr( Message *p_message )
        : message( p_message ) {
        if ( message != nullptr ) message->markPointerReceived() ;
    }

    template< class T , int Terminator , class NonTrivial >
    Message< T , Terminator , NonTrivial >::Ptr::~Ptr() {
        giveBack() ;
    }

    template< class T , int Terminator , class NonTrivial >
    Message< T , Terminator , NonTrivial >::Ptr::Ptr( Ptr &&other ) noexcept
        : message( other.message ) {
        other.message = nullptr ;
    }

    template< class T , int Terminator , class NonTrivial >
    typename Message< T , Terminator , NonTrivial >::Ptr &Message< T , Terminator , NonTrivial >::Ptr::operator=( Ptr &&other ) noexcept {
        if ( this != &other ) {
            giveBack() ;
            message = other.message ;
            other.message = nullptr ;
        }
        return *this ;
    }

    template< class T , int Terminator , class NonTrivial >
    Message< T , Terminator , NonTrivial >::Ptr::operator bool() const {
        return message != nullptr ;
    }

    template< class T , int Terminator , class NonTrivial >
    Message< T , Terminator , NonTrivial > &Message< T , Terminator , NonTrivial >::Ptr::operator*() const {
        return *message ;
    }

    template< class T , int Terminator , class NonTrivial >
    Message< T , Terminator , NonTrivial > *Message< T , Terminator , NonTrivial >::Ptr::operator->() const {
        return message ;
    }

    template< class T , int Terminator , class NonTrivial >
    void Message< T , Terminator , NonTrivial >::Ptr::giveBack() {
        if ( message == nullptr ) return ;
        message->giveBack() ;
        message = nullptr ;
    }
}
