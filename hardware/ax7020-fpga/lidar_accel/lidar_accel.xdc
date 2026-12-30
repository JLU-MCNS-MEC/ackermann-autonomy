# AX7020 4 PL User LEDs (active-LOW: 0=ON, 1=OFF)
set_property PACKAGE_PIN M14 [get_ports {led_n[0]}]
set_property PACKAGE_PIN M15 [get_ports {led_n[1]}]
set_property PACKAGE_PIN K16 [get_ports {led_n[2]}]
set_property PACKAGE_PIN J16 [get_ports {led_n[3]}]

set_property IOSTANDARD LVCMOS33 [get_ports {led_n[0]}]
set_property IOSTANDARD LVCMOS33 [get_ports {led_n[1]}]
set_property IOSTANDARD LVCMOS33 [get_ports {led_n[2]}]
set_property IOSTANDARD LVCMOS33 [get_ports {led_n[3]}]

# J11 40-pin Header (far from power port): 1x CAN0 (EMIO) + 1x Hardware PWM
#   J11 Pin 3 = F17 (CAN0_TX -> connect to 3.3V CAN transceiver TXD)
#   J11 Pin 4 = F16 (CAN0_RX -> connect to 3.3V CAN transceiver RXD)
#   J11 Pin 5 = F20 (PWM_OUT -> 3.3V 10ns-resolution hardware PWM)
#   J11 Pin 1 = GND, J11 Pin 39/40 = +3.3V
set_property PACKAGE_PIN F17 [get_ports can0_tx]
set_property PACKAGE_PIN F16 [get_ports can0_rx]
set_property PACKAGE_PIN F20 [get_ports pwm_out]

set_property IOSTANDARD LVCMOS33 [get_ports can0_tx]
set_property IOSTANDARD LVCMOS33 [get_ports can0_rx]
set_property IOSTANDARD LVCMOS33 [get_ports pwm_out]
