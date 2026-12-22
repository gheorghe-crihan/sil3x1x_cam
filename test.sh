#!/bin/sh
echo newfs  -U -b 32768 -f 4096 /dev/da0e
dd if=/dev/da0 of=/dev/null bs=64k count=100
