.. zephyr:board:: xmc48_relax_ecat_kit

Overview
********

The `XMC4800 Relax EtherCAT Kit`_ is an evaluation kit for the Infineon XMC4800
microcontroller, an Arm® Cortex®-M4F with an integrated EtherCAT SubDevice
controller. It consists of the XMC4700/XMC4800 Relax Kit base board and the
XMC EtherCAT PHY Board, which plugs into the pin headers X1 and X2.

Hardware
********

- XMC4800-F144x2048 in LQFP144, up to 144 MHz, 2048 KB flash, 352 KB RAM
- 10/100 Mbit/s Ethernet with KSZ8081 PHY
- CAN transceiver. The bus is not terminated on the board
- 32-Mbit serial flash (N25Q032A) and microSD card slot
- Two user LEDs and two user buttons
- Arduino compatible headers (3.3 V) and two 40-pin headers, X1 and X2
- On-board SEGGER J-Link with virtual COM port (X101)
- USB device connector (X100)

Supported Features
==================

.. zephyr:board-supported-hw::

Connections and IOs
===================

+-----------------+----------------------------------+--------------------------+
| Function        | Pins                             | Peripheral               |
+=================+==================================+==========================+
| Console         | P1.5 (TX), P1.4 (RX)             | USIC0 channel 0          |
+-----------------+----------------------------------+--------------------------+
| LED1, LED2      | P5.9, P5.8                       | GPIO, active high        |
+-----------------+----------------------------------+--------------------------+
| BUTTON1,        | P15.13, P15.12                   | GPIO, active low, polled |
| BUTTON2         |                                  |                          |
+-----------------+----------------------------------+--------------------------+
| CAN             | P1.12 (TX), P1.13 (RX)           | CAN node 1               |
+-----------------+----------------------------------+--------------------------+
| Serial flash    | P4.2 (SCK), P4.3 (CS),           | USIC2 channel 1          |
|                 | P4.7 (MOSI), P4.6 (MISO)         |                          |
+-----------------+----------------------------------+--------------------------+
| Arduino UART    | P2.14 (TX), P2.15 (RX)           | USIC1 channel 0          |
+-----------------+----------------------------------+--------------------------+
| Arduino SPI     | P3.9 (SCK), P3.8 (MOSI),         | USIC2 channel 0          |
|                 | P3.7 (MISO), P3.10 (CS)          |                          |
+-----------------+----------------------------------+--------------------------+
| Arduino I2C     | P0.13 (SCL), P3.15 (SDA)         | USIC1 channel 1          |
+-----------------+----------------------------------+--------------------------+

The GPIOs on the headers X1 and X2 are available through the ``xmc_relax_x1``
and ``xmc_relax_x2`` nodes, using the header pin number as the GPIO number.
On version 1 of the base board, the silkscreen for X2 pin 15 is wrong: the pin
is P6.3.

The LEDs of the EtherCAT PHY Board are available with the
:ref:`xmc_ecat_phy` shield.

Programming and Debugging
*************************

.. zephyr:board-supported-runners::

Connect the debug connector X101 to the host. The console is available on the
virtual COM port with 115200 baud, 8 data bits, no parity and 1 stop bit.

.. zephyr-app-commands::
   :zephyr-app: samples/hello_world
   :board: xmc48_relax_ecat_kit
   :goals: build flash

OpenOCD can be used in place of the SEGGER J-Link software:

.. code-block:: console

   west flash --runner openocd

References
**********

.. target-notes::

.. _XMC4800 Relax EtherCAT Kit:
   https://www.infineon.com/cms/en/product/evaluation-boards/kit_xmc48_relax_ecat_v1/
