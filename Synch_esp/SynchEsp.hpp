#pragma once

#include <cstdint>
#include <cstddef>
#include <type_traits>
#include <array>

#include "baseUart.hpp"
#include "Message.hpp"
#include "Courier.hpp"



namespace Sync {


    /*-----------------------------------------------------------*/

    namespace Concept {
        /**
         * true if M can be the message type of EspUart: an Agua::Message that can be
         * default-constructed, copied and moved.
         */
        template< class M >
        inline constexpr bool SynchMessage = Agua::isMessage< M >::value &&
            std::is_default_constructible_v< M > &&
            std::is_copy_constructible_v< M > && std::is_copy_assignable_v< M > &&
            std::is_move_constructible_v< M > && std::is_move_assignable_v< M > ;
    }

    /*-----------------------------------------------------------*/

    /**
     * Platform bundle of EspUart, what it runs on ( OS and UART types ):
     * - uartConfig_t , port_t: UART configuration and port number.
     * - TaskHandle , EventGroup: types of Mission, see ::Concept::MissionPlatform.
     * - EventQueue: handle of the UART event queue.
     * - Mutex: default-constructible, with lock() and unlock().
     *
     * Both bundles are passed on from EspUart to Courier and Mission, each level uses the types it
     * needs. The defaults DefaultPlatformBundle and DefaultBehaviourBundle are provided by the
     * implementation ( esp: /esp/freertos/SynchEsp.cpp ). To swap one type, derive from the default and replace
     * that member.
     *
     * Example usage:
     * @code{c}
     * struct MyPlatform  : Sync::DefaultPlatformBundle  { using Mutex = MyMutex ; } ;
     * struct MyBehaviour : Sync::DefaultBehaviourBundle { using Transport = MyTransport ; } ;
     *
     * Sync::EspUart< Msg , 32 >                             // everything default
     * Sync::EspUart< Msg , 32 , MyPlatform , MyBehaviour >  // own bundles
     * @endcode
     */
    namespace Concept {
        namespace detail {
            template< class P , class = void >
            struct IsSynchPlatform : std::false_type {} ;
            template< class P >
            struct IsSynchPlatform< P , std::void_t< typename P::uartConfig_t , typename P::port_t , typename P::EventQueue , typename P::Mutex > >
                : std::bool_constant< ::Concept::MissionPlatform< P > > {} ;
        }

        /**
         * true if P can be the Platform bundle of EspUart.
         */
        template< class P >
        inline constexpr bool SynchPlatform = detail::IsSynchPlatform< P >::value ;
    }

    /**
     * Fully custom Platform bundle of EspUart, see Concept::SynchPlatform.
     *
     * @param UartConfig_t UART configuration.
     * @param Port_t UART port number.
     * @param TaskHandle_t OS specified task handle .
     * @param EventGroup_t Event group type.
     * @param EventQueue_t Handle of the UART event queue.
     * @param Mutex_t Mutex type.
     */
    template<
        class UartConfig_t ,
        class Port_t ,
        class TaskHandle_t ,
        class EventGroup_t ,
        class EventQueue_t ,
        class Mutex_t
    >
    struct PlatformBundle {
        using uartConfig_t = UartConfig_t ;
        using port_t       = Port_t ;
        using TaskHandle   = TaskHandle_t ;
        using EventGroup   = EventGroup_t ;
        using EventQueue   = EventQueue_t ;
        using Mutex        = Mutex_t ;
    };

    /**
     * Behaviour bundle of EspUart, how it works:
     * - FromMission , FromExecution: event layouts of the transfer task, see
     *   ::Concept::CourierBehaviour.
     * - Transport: functor type with template< class Self > bool operator()( Self& ), one transfer
     *   step.
     * - Config: object kept by EspUart. It configures the UART and gives its event queue, see
     *   Concept::SynchUartConfig.
     */
    namespace Concept {
        namespace detail {
            template< class B , class = void >
            struct IsSynchBehaviour : std::false_type {} ;
            template< class B >
            struct IsSynchBehaviour< B , std::void_t< typename B::Config > > : std::bool_constant< ::Concept::CourierBehaviour< B > > {} ;
        }

        /**
         * true if B can be the Behaviour bundle of EspUart.
         */
        template< class B >
        inline constexpr bool SynchBehaviour = detail::IsSynchBehaviour< B >::value ;

        namespace detail {
            template< class C , class P , class = void >
            struct IsSynchUartConfig : std::false_type {} ;
            template< class C , class P >
            struct IsSynchUartConfig< C , P , std::void_t<
                    decltype( std::declval< C& >().configure() ) ,
                    decltype( std::declval< C& >().discardInput() ) ,
                    decltype( std::declval< C& >().eventQueue() ) > >
                : std::bool_constant<
                    std::is_constructible_v< C , typename P::uartConfig_t , typename P::port_t , int , int > &&
                    std::is_same_v< decltype( std::declval< C& >().configure() ) , bool > &&
                    std::is_same_v< decltype( std::declval< C& >().eventQueue() ) , typename P::EventQueue > > {} ;
        }

        /**
         * true if C can be the Config of a Behaviour bundle, for the types of the Platform bundle
         * P. C must have:
         * - C( uartConfig_t , port_t , int rxPin , int txPin ).
         * - bool configure(): configures the UART and creates its event queue. After false, the
         *   next listen() tries again.
         * - EventQueue eventQueue(): copy of the queue's handle, valid after configure().
         * - void discardInput(): drops the received bytes and the queued events. Called while the
         *   transfer task sleeps or isn't running.
         *
         * @param C Config type.
         * @param P Platform bundle.
         */
        template< class C , class P >
        inline constexpr bool SynchUartConfig = detail::IsSynchUartConfig< C , P >::value ;
    }

    /**
     * Fully custom Behaviour bundle of EspUart, see Concept::SynchBehaviour.
     *
     * @param FromMission_t Mission -> execution layout of the transfer task.
     * @param FromExecution_t Execution -> Mission layout of the transfer task.
     * @param Transport_t Transfer step.
     * @param Config_t UART configuration object.
     */
    template<
        class FromMission_t ,
        class FromExecution_t ,
        class Transport_t ,
        class Config_t
    >
    struct BehaviourBundle {
        using FromMission   = FromMission_t ;
        using FromExecution = FromExecution_t ;
        using Transport     = Transport_t ;
        using Config        = Config_t ;
    };

    /* Defaults - defined by the implementation ( esp: SynchEsp.cpp ). */
    struct DefaultPlatformBundle ;
    struct DefaultBehaviourBundle ;


    /**
     * UART receiver storing complete messages in the background.
     *
     * A transfer task reads the received bytes straight into a ring of messages. Finished messages
     * are taken with receive() ( a copy ) or receivePtr() ( in place ). When the ring is full, the
     * oldest message is overwritten, except for messages held by a Message_t::Ptr.
     *
     * The object must never be copied or moved, because its task refers to it.
     *
     * @param Message_t Message type, see Concept::SynchMessage.
     * @param AnswerBuffSize Number of finished messages kept.
     * @param Platform What it runs on, see Concept::SynchPlatform.
     * @param Behaviour How it works, see Concept::SynchBehaviour.
     *
     * Example usage:
     * @code{c}
     * struct Line { char text[ 32 ] ; } ;
     * using LineMessage = Agua::Message< Line , '\n' > ;
     *
     * uart_config_t uartCfg {} ;
     * uartCfg.baud_rate = 115200 ;
     *
     * Sync::EspUart< LineMessage , 32 > uart { uartCfg , UART_NUM_1 , rxPin , txPin } ;
     *
     * if ( uart.listen() ) {
     *     LineMessage line ;
     *     if ( uart.receive( line ) ) use( line.value() , line.writtenBytes() ) ;
     * }
     * @endcode
     */
    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Platform = DefaultPlatformBundle,
        class Behaviour = DefaultBehaviourBundle
    >
    class EspUart : public  Uart<EspUart<Message_t, AnswerBuffSize, Platform, Behaviour>> {
        static_assert( Concept::SynchMessage< Message_t > , "EspUart: Message_t must be an Agua::Message< T , Terminator , NonTrivial >" ) ;
        static_assert( Concept::SynchPlatform< Platform > , "EspUart: Platform must provide uartConfig_t , port_t , TaskHandle , EventGroup , EventQueue , Mutex" ) ;
        static_assert( Concept::SynchBehaviour< Behaviour > , "EspUart: Behaviour must provide FromMission , FromExecution , Transport , Config" ) ;
        static_assert( Concept::SynchUartConfig< typename Behaviour::Config , Platform > , "EspUart: Behaviour::Config must provide Config( uartConfig_t , port_t , int rxPin , int txPin ) , bool configure() , EventQueue eventQueue() , void discardInput()" ) ;

    public:
        /**
         * Which message is received:
         * - next: the oldest unread one.
         * - newest: the last finished one, even if it was already read.
         */
        enum class ReceiveMode : uint8_t {
            next = 0   ,
            newest = 1 << 1  } ;

        using message_t = Message_t ;

        /**
         * Layout with the named bits of eventGroup().
         */
        using fromExecutionEvent = typename Behaviour::FromExecution ;

    private:
        using uartConfig_t = typename Platform::uartConfig_t ;
        using port_t       = typename Platform::port_t ;
        using eventQueue_t = typename Platform::EventQueue ;
        using Mutex        = typename Platform::Mutex ;
        using UartConfig   = typename Behaviour::Config ;
        using Transport    = typename Behaviour::Transport ;

        using Courier_t =  ::Courier< Platform , Behaviour , EspUart > ;

        /* configures the UART , its driver creates and owns the event queue */
        UartConfig uartCfg ;
        /* copy of uartCfg.eventQueue() , taken in the first listen() - the queue exists only after uartCfg.configure() */
        eventQueue_t uartEvents {} ;
        port_t uartNum;

        /* set by the first successful uartCfg.configure() in listen() */
        bool configured { false } ;

        /* guards rxBuffer: the transfer task finishes messages , the user's task receives them (copy or pointer) */
        Mutex lock {} ;

        /* Received messages. Bytes are written straight into the pending entry ; a finished message stays
         * where it is (no copy). Written in ring order ( continuously , overwriting ) , entries held by
         * Message_t::Ptr are skipped. The pending entry is never visible to the user. */
        static constexpr std::size_t rxBufferSize { AnswerBuffSize + 1 } ;   /* + 1 - pending entry */
        std::array< Message_t , rxBufferSize > rxBuffer {} ;
        /* being written by the transport ( through TransportAccess ) - never visible to the user
         * (held , so nothing else takes it) ; empty - every entry is held by Message_t::Ptr , received bytes are dropped */
        typename Message_t::Ptr rxPendingEntry { &rxBuffer[ 0 ] } ;
        std::size_t rxNewestEntryIdx { rxBufferSize } ;     /* newest finished message           ( rxBufferSize - none ) */
        std::size_t rxNextReadEntryIdx { rxBufferSize } ;   /* last read + 1 = oldest unread one  ( rxBufferSize - none unread ) */
        std::uint32_t lostMessages { 0 } ;                  /* times received bytes were dropped - rxPendingEntry was empty ( TransportAccess::resumePendingMessage() ) */

        /* optional hook called after every completed message (from the transfer task) */
        void (*storedCallback)( void* ) { nullptr } ;
        void * storedArg { nullptr } ;

        /* declared last - its task may only run once everything above exists */
        Courier_t answerCourier { *this };


        /* after a transfer failure: drops the UART's input and the pending message , resumes the transfer */
        void verifyCourier() ;

        /* call under lock: rxNextReadEntryIdx -> next unread one up to rxNewestEntryIdx ( none - rxBufferSize )
         * ( receive side , and TransportAccess when the oldest unread one is overwritten ) */
        void advanceNextRead() ;

    public:
        /**
         * The only part of EspUart the transport may use. Every member is private and only
         * Transport is a friend.
         */
        class TransportAccess {
            friend Transport ;
            friend EspUart ;                                  /* only EspUart creates it */

            EspUart &owner ;
            explicit TransportAccess( EspUart &p_owner ) ;

            /**
             * Returns the UART port.
             *
             * @return Port number given to the constructor of EspUart.
             */
            port_t uartPort() const ;

            /**
             * Returns the UART event queue.
             *
             * @return Handle of the queue created by Config.
             */
            eventQueue_t uartEvents() const ;

            /**
             * Returns the message being written. The transport writes at
             * pendingEntry()->writableSpace().
             *
             * @return Handle of the message, empty when every entry is held by the user.
             */
            typename Message_t::Ptr &pendingEntry() ;

            /**
             * Makes the complete pendingEntry() visible to the user and takes the next free entry,
             * in ring order. Then calls the message-stored callback.
             *
             * When no entry is free, pendingEntry() becomes empty and the finished message stays
             * available.
             */
            void finishPendingMessage() ;

            /**
             * Tries again to take a free entry when pendingEntry() is empty.
             *
             * @return true if there is a pending entry. false if every entry is still held; the
             *   failure is counted, see countLostMessages().
             */
            bool resumePendingMessage() ;

            /**
             * Starts pendingEntry() over, if there is one. Called when bytes were lost.
             */
            void discardPendingMessage() ;

            /**
             * Makes the first entry not held by the user the pending one, in ring order. Must be
             * called under the lock of the owner.
             *
             * @param after Index the search starts after. This entry itself is not taken.
             *
             * @return true if an entry was taken, false if all others are held.
             */
            bool takePendingEntry( std::size_t after ) ;
        } ;

        /**
         * Returns the gate for the transport. Only Transport can use it, as everything in it is
         * private.
         *
         * @return Access object for one transfer step.
         */
        TransportAccess transportAccess() ;

    public:
        /**
         * Creates the receiver. The UART isn't touched until listen().
         *
         * @param p_uartCfg UART parameters.
         * @param p_uartNum UART port.
         * @param p_rxPin Receive pin.
         * @param p_txPin Transmit pin.
         */
        EspUart(uartConfig_t p_uartCfg,
                 port_t p_uartNum,
                 int p_rxPin,
                 int p_txPin ) ;

        /**
         * Starts receiving. The first call also configures the UART with Config.
         *
         * A transfer failure ( e.g. UART overflow ) pauses the transfer until listen() is called
         * again, so call it regularly, e.g. before every read. Bytes received during the pause are
         * dropped. When everything works the call changes nothing.
         *
         * @return true if the transfer task is running. false if the configuration or the task
         *   creation failed; listen() can be called again.
         */
        bool listen() ;

        /**
         * Stops the transfer task and waits until it finishes, also after a transfer failure.
         * Messages received so far stay available and listen() can start the task again.
         *
         * @return true if the task finished or wasn't running.
         */
        bool stopListening() ;

        /**
         * Sets the function called after every finished message. Must be called before listen().
         *
         * The callback runs in the transfer task, so it should be short. It may call receive() and
         * receivePtr().
         *
         * @param callback Function to call, nullptr for none.
         * @param arg Argument passed to the callback.
         */
        void setMessageStoredCallback( void (*callback)( void* ) , void * arg ) ;

        /**
         * Copies a message, without blocking. ReceiveMode::next also marks it as read.
         *
         * @param mode Which message to copy, see ReceiveMode.
         * @param destination The message is copied here.
         *
         * @return true if a message was copied, false if there was none.
         */
        template< ReceiveMode mode = ReceiveMode::next >
        bool receive( Message_t &destination ) ;

        /**
         * Returns a message without copying it and without blocking. The message is marked as
         * read.
         *
         * It isn't overwritten until it is given back, which happens when the handle leaves scope
         * or with Ptr::giveBack(). A message held by one handle isn't returned again until then.
         *
         * @param mode Which message to return, see ReceiveMode.
         *
         * @return Handle of the message, empty if there was none or if the newest one is already
         *   held.
         */
        template< ReceiveMode mode = ReceiveMode::next >
        typename Message_t::Ptr receivePtr() ;

        /**
         * Returns how many times received bytes were dropped, because every entry was held by a
         * Message_t::Ptr.
         *
         * @return Number of drops since the object was created.
         */
        std::uint32_t countLostMessages() ;

        /**
         * Returns the event group of the transfer task, see Courier::eventGroup().
         *
         * @return Reference to the event group.
         */
        typename Courier_t::eventGroup_t &eventGroup() ;
    };
}
#include "SynchEsp.cpp"
