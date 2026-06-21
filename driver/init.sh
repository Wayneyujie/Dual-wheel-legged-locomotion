#!/bin/bash
cmd=$1
if [ "$cmd" == "open" ]; then
    i2ctransfer -f -y 7 w2@0x74 0x6 0x9f
    i2ctransfer -f -y 7 w2@0x74 0x7 0x3f
elif [ "$cmd" == "close" ]; then
    i2ctransfer -f -y 7 w2@0x74 0x6 0xff
    i2ctransfer -f -y 7 w2@0x74 0x7 0xff
fi