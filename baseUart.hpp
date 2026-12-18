#pragma once
#include "etl/utility.h"




/**
 * CRTP base of the UART classes: forwards receive() to the implementation, without virtual
 * functions.
 *
 * @param Mode The implementation, deriving from Uart< Mode >.
 */
template <class Mode>
class Uart {
public:
    /**
     * Receives a message with the implementation's receive().
     *
     * @param args Arguments of the implementation's receive().
     *
     * @return The result of the implementation's receive().
     */
    template <typename... Args>
    bool receive(Args&&... args){
        return static_cast<Mode*>(this)->receive(etl::forward<Args>(args)...);
    }
};


