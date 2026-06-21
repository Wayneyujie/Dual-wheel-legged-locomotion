#!/bin/bash

# RLC602 Register Write Function
# Usage: rlc602_write <address> <data>
# Example: rlc602_write 0x1234 0xAB
#

rlc602_write() {
    local addr=$1
    local data=$2

    # Extract high and low bytes of 16-bit address
    local addr_high=$(( (addr >> 8) & 0xFF ))
    local addr_low=$(( addr & 0xFF ))

    # Execute i2ctransfer command
    i2ctransfer -f -y 7 w3@0x60 "$addr_high" "$addr_low" "$data"
    echo "Write [0x$(printf '%04X' $addr)] = 0x$(printf '%02X' $data)"
}

rlc602_read() {
    local addr=$1

    # Extract high and low bytes of 16-bit address
    local addr_high=$(( (addr >> 8) & 0xFF ))
    local addr_low=$(( addr & 0xFF ))

    # Execute i2ctransfer command and return the read value
    local result=$(i2ctransfer -f -y 7 w2@0x60 "$addr_high" "$addr_low" r1)
    echo "$result"
}

# RLC602 Register Table
rlc602_write_table() {
    echo "=== RLC602 Initialization ==="

    rlc602_write 0x0000 0x01
    sleep 0.1
    #--RLC99602    DES
    rlc602_write 0x78DB 0x6A
    rlc602_write 0x9CB0 0x3F
    rlc602_write 0x9C0F 0x01
    rlc602_write 0x9CA5 0x0C
    rlc602_write 0x9C9D 0xFE
    rlc602_write 0x9C9E 0xEB
    rlc602_write 0x9C9F 0xAF
    rlc602_write 0x8017 0xFD #L0
    rlc602_write 0x807C 0x88
    rlc602_write 0x807E 0x11
    rlc602_write 0x8254 0x00
    rlc602_write 0x80CE 0x76
    rlc602_write 0x80EF 0xD6
    rlc602_write 0x80F1 0x2A
    rlc602_write 0x8040 0x57
    rlc602_write 0x8008 0x90
    #Clock Intializetion
    #--Set Lane Rate  #L0 0x16
    rlc602_write 0x0083 0xDF
    rlc602_write 0x0082 0xF8
    #--Close Lane
    rlc602_write 0x8401 0x01
    rlc602_write 0x8801 0x01
    rlc602_write 0x8C01 0x01
    rlc602_write 0x9001 0x01
    rlc602_write 0x9401 0x01
    rlc602_write 0x1437 0x00
    rlc602_write 0x9C00 0x01
    #--Sleep 0x50ms
    sleep 0.05
    #--mipiA is 1700 Mbps/lane.1x4
    rlc602_write 0x0017 0x00
    #--Mipi Cphy A
    rlc602_write 0x0406 0x09
    rlc602_write 0x0442 0x00
    rlc602_write 0x0443 0x00
    rlc602_write 0x04E8 0x1F
    rlc602_write 0x046A 0x00
    rlc602_write 0x0554 0x19
    rlc602_write 0x0565 0x1C
    rlc602_write 0x04B9 0x14
    rlc602_write 0x04E0 0x1B
    rlc602_write 0x04E7 0x3F
    rlc602_write 0x0600 0xC4
    #--Mipi Cphy A Rate
    rate=$1
    if [ $rate -eq 1800 ]; then
        rlc602_write 0x0411 0x90
        rlc602_write 0x044E 0x00
    elif [ $rate -eq 1700 ]; then
        rlc602_write 0x0411 0x88
        rlc602_write 0x044E 0x00
    elif [ $rate -eq 1600 ]; then
        rlc602_write 0x0411 0x80
        rlc602_write 0x044E 0x00
    elif [ $rate -eq 1500 ]; then
        rlc602_write 0x0411 0x78
        rlc602_write 0x044E 0x00
    elif [ $rate -eq 1400 ]; then
        rlc602_write 0x0411 0x70
        rlc602_write 0x044E 0x00
    elif [ $rate -eq 1300 ]; then
        rlc602_write 0x0411 0x68
        rlc602_write 0x044E 0x00
    elif [ $rate -eq 1200 ]; then
        rlc602_write 0x0411 0xC0
        rlc602_write 0x044E 0x00
    elif [ $rate -eq 1000 ]; then
        rlc602_write 0x0411 0xA0
        rlc602_write 0x044E 0x01
    elif [ $rate -eq 900 ]; then
        rlc602_write 0x0411 0x90
        rlc602_write 0x044E 0x01
    elif [ $rate -eq 800 ]; then
        rlc602_write 0x0411 0x80
        rlc602_write 0x044E 0x01
    elif [ $rate -eq 700 ]; then
        rlc602_write 0x0411 0x70
        rlc602_write 0x044E 0x01
    fi
    rlc602_write 0x04B9 0x14
    #--Mipi Controller A
    rlc602_write 0x0603 0x40
    rlc602_write 0x0602 0x08
    rlc602_write 0x0601 0x81
    rlc602_write 0x0617 0x80
    rlc602_write 0x061B 0x80
    rlc602_write 0x061F 0x81
    rlc602_write 0x0623 0x82
    rlc602_write 0x0627 0x83
    #--Mipi Controller A Rate
    if [ $rate -eq 1800 ]; then
        rlc602_write 0x0607 0x2c
        rlc602_write 0x0606 0x07
        rlc602_write 0x0605 0x12
    elif [ $rate -eq 1700 ]; then
        rlc602_write 0x0607 0x28
        rlc602_write 0x0606 0x06
        rlc602_write 0x0605 0x11
    elif [ $rate -eq 1600 ]; then
        rlc602_write 0x0607 0x30
        rlc602_write 0x0606 0x05
        rlc602_write 0x0605 0x10
    elif [ $rate -eq 1500 ]; then
        rlc602_write 0x0607 0x30
        rlc602_write 0x0606 0x05
        rlc602_write 0x0605 0x10
    elif [ $rate -eq 1400 ]; then
        rlc602_write 0x0607 0x1E
        rlc602_write 0x0606 0x05
        rlc602_write 0x0605 0x0E
    elif [ $rate -eq 1300 ]; then
        rlc602_write 0x0607 0x1D
        rlc602_write 0x0606 0x03
        rlc602_write 0x0605 0x0D
    elif [ $rate -eq 1200 ]; then
        rlc602_write 0x0607 0x28
        rlc602_write 0x0606 0x0A
        rlc602_write 0x0605 0x1A
    elif [ $rate -eq 1000 ]; then
        rlc602_write 0x0607 0x40
        rlc602_write 0x0606 0x08
        rlc602_write 0x0605 0x0F
    elif [ $rate -eq 900 ]; then
        rlc602_write 0x0607 0x40
        rlc602_write 0x0606 0x06
        rlc602_write 0x0605 0x0A
    elif [ $rate -eq 800 ]; then
        rlc602_write 0x0607 0x40
        rlc602_write 0x0606 0xD5
        rlc602_write 0x0605 0x07
    elif [ $rate -eq 700 ]; then
        rlc602_write 0x0607 0x30
        rlc602_write 0x0606 0x03
        rlc602_write 0x0605 0x05
    fi
    rlc602_write 0x0604 0x0A

    # rlc602_write 0x0478 0x30
    # rlc602_write 0x0443 0x3f
    #--VideoStream
    rlc602_write 0x0040 0x00
    rlc602_write 0x003F 0x00
    rlc602_write 0x003E 0x00
    rlc602_write 0x0021 0x80
    rlc602_write 0x0031 0x80
    rlc602_write 0x0032 0x01

    #--关流操作
    rlc602_write 0x0021 0x82
    rlc602_write 0x0031 0x82
    ret=$(rlc602_read 0x0200)
    if [[ "$ret" == "0x00" ]]; then
        rlc602_write 0x003f 0x0f
    elif [[ "$ret" == "0x01" ]]; then
        rlc602_write 0x0040 0x0c
        rlc602_write 0x003f 0x02
    fi

    #--Routing CFG
    rlc602_write 0x0045 0x00
    rlc602_write 0x0120 0x01
    rlc602_write 0x0121 0x00
    rlc602_write 0x78E2 0x07
    rlc602_write 0x7A1E 0x00
    rlc602_write 0x7A21 0x00
    rlc602_write 0xB800 0x1f
    rlc602_write 0xB80F 0x01
    rlc602_write 0xB810 0x10
    rlc602_write 0xB811 0x32
    rlc602_write 0xB812 0x54
    rlc602_write 0x7876 0x01
    rlc602_write 0xB820 0x1f
    rlc602_write 0x78D7 0x01
    rlc602_write 0xB866 0x01
    rlc602_write 0x7800 0x01
    ret=$(rlc602_read 0x0200)
    if [[ "$ret" == "0x00" ]]; then
        rlc602_write 0x003f 0x0d
        rlc602_write 0x0031 0x80
    elif [[ "$ret" == "0x01" ]]; then
        rlc602_write 0x0040 0x04
        rlc602_write 0x0031 0x80
    fi

    echo "=== Initialization Complete ==="
}

# Run if executed directly
if [[ "${BASH_SOURCE[0]}" == "${0}" ]]; then
    rlc602_write_table $1
fi

sleep 1
ret=$(rlc602_read 0x58b6)
echo "=== Read 0x58b6: $ret ==="
sleep 1
ret=$(rlc602_read 0x58b6)
echo "=== Read 0x58b6: $ret ==="
