## FNC I/O Expander

An implementation of the [FluidNC I/O expander protocol](http://wiki.fluidnc.com/en/config/uart_sections#channel-io) for Raspberry Pi RP2xxx processors.

It uses the same I/O configuration as the [FluidNC Airedale](http://wiki.fluidnc.com/en/hardware/official/airedale) expansion board:

* Up to 8 digital inputs.
* Up to 10 digital outputs. Can be reconfigured for PWM.
* One RGB LED.
* Passthrough mode for pendant. This can be redirected to a Bluetooth port instead of the UART port.

A [plugin for grblHAL](https://github.com/grblHAL/Plugins_misc/#fluidnc-io-expander) is available, this can also be used with the original FluidNC Airedale board.  

---
2026-02-02
