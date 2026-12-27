.. _xmc_ecat_phy:

Infineon XMC EtherCAT PHY Board
###############################

Overview
********

The XMC EtherCAT PHY Board plugs into the headers X1 and X2 of the XMC4800 Relax
Kit. It provides two 100BASE-TX PHYs for the EtherCAT IN and OUT ports, the
EtherCAT RUN and ERR LEDs, and eight user LEDs.

The shield definition supports the user LEDs and the EtherCAT controller of the
XMC4800 with both PHYs. The driver
(:dtcompatible:`infineon,xmc4xxx-ecat`) gives access to the controller and emulates
its EEPROM, but does not contain an EtherCAT stack. The content of the EEPROM is
kept in the ``ecat-eeprom`` partition, 512 KB from offset 0x100000 of the
internal flash.

+------+--------+
| LED  | Pin    |
+======+========+
| LED1 | P1.14  |
+------+--------+
| LED2 | P0.14  |
+------+--------+
| LED3 | P3.14  |
+------+--------+
| LED4 | P0.15  |
+------+--------+
| LED5 | P1.2   |
+------+--------+
| LED6 | P3.13  |
+------+--------+
| LED7 | P5.3   |
+------+--------+
| LED8 | P3.11  |
+------+--------+

Requirements
************

The shield requires a board that defines the ``xmc_relax_x1`` and
``xmc_relax_x2`` GPIO nexus nodes, such as :zephyr:board:`xmc48_relax_ecat_kit`.

Programming
***********

Set ``--shield xmc_ecat_phy`` when you invoke ``west build``:

.. zephyr-app-commands::
   :zephyr-app: samples/basic/blinky
   :board: xmc48_relax_ecat_kit
   :shield: xmc_ecat_phy
   :goals: build
