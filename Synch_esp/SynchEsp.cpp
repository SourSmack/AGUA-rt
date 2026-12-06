namespace synch {

    template<
        class Message_t,
        std::size_t AnswerBuffSize,
        class Recipe
    >
    SynchEsp<Message_t, AnswerBuffSize, Recipe>::SynchEsp(
        uart_config_t p_uartCfg,
        uart_port_t p_uartNum,
        int p_rxPin,
        int p_txPin,
        Courier_t &p_answerCourier,
        uint16_t p_messageSize)
        : uartCfg(p_uartCfg),
          uartNum(p_uartNum),
          rxPin(p_rxPin),
          txPin(p_txPin),
          answerCourier(p_answerCourier),
          messageSize(p_messageSize)
    {}

}
