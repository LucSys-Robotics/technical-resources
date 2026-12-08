#CP2102 serial 0006 set alias to wheeltec_mmwave_radar
echo  'KERNEL=="ttyUSB*", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60",ATTRS{serial}=="0006", MODE:="0660", GROUP:="dialout", SYMLINK+="wheeltec_mmwave_radar"' >/etc/udev/rules.d/wheeltec_mmwave_radar.rules
#CH9102, with the matching driver installed serial 0006 set alias to wheeltec_mmwave_radar
echo  'KERNEL=="ttyCH343USB*", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d4",ATTRS{serial}=="0006", MODE:="0660", GROUP:="dialout", SYMLINK+="wheeltec_mmwave_radar"' >/etc/udev/rules.d/wheeltec_mmwave_radar2.rules
#CH9102, without the matching driver installed serial 0006 set alias to wheeltec_mmwave_radar
echo  'KERNEL=="ttyACM*", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d4",ATTRS{serial}=="0006", MODE:="0660", GROUP:="dialout", SYMLINK+="wheeltec_mmwave_radar"' >/etc/udev/rules.d/wheeltec_mmwave_radar3.rules

service udev reload
sleep 2
service udev restart
