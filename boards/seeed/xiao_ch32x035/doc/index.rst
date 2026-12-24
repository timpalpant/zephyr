.. zephyr:board:: xiao_ch32x035

Overview
********

The Seeed Studio XIAO CH32X035 is a small board with the WCH CH32X035G8U6: a
QingKe V4C RISC-V core at 48 MHz, 62 KB of flash and 20 KB of SRAM. The first
16 KB of flash hold the TinyUF2 bootloader, which leaves 46 KB for the
application.

Hardware
********

.. zephyr:board-supported-hw::

- D4 (PC19) and D5 (PC18) are also the debug pins. To use them for I2C or as
  GPIOs, set ``wch,sdi-disable`` on ``&pinctrl``.
- The R key is an ordinary GPIO (``sw0``). It does not reset the chip.
- The board enables USB endpoints 0 to 3, enough for one CDC ACM port. Raise
  ``num-bidir-endpoints`` of ``&zephyr_udc0`` (up to 8) for larger devices.

Programming and Debugging
*************************

.. zephyr:board-supported-runners::

Hold R while connecting USB to start the bootloader, then flash:

.. zephyr-app-commands::
   :zephyr-app: samples/hello_world
   :board: xiao_ch32x035
   :goals: build flash

The console is on D6 (TX) and D7 (RX) at 115200 baud.
