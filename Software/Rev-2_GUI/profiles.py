#Decoder address and enable 
PIN_A = "C0"
PIN_B = "C1"
PIN_C = "C2"

# Board controls
PIN_TR = "C3"
PIN_VEN = "C4"
PIN_VPF = "C5"
PIN_DID = "C6"
PIN_G1 = "C7"

# SPI
PIN_CLK = "SCK"
PIN_MOSI = "MOSI"
PIN_MISO = "MISO"

#Decoder to Output Mapping
#Maps decoder output to one of the 4 phase shifters or 4 attenuators
PS_MUX = {0: 7, 1: 6, 2: 5, 3: 4}
ATTN_MUX = {0: 0, 1: 1, 2: 2, 3: 3}