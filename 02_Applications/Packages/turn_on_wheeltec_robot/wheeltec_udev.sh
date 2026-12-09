#CP2102 serial 0002 set alias to wheeltec_controller
echo  'KERNEL=="ttyUSB*",      ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60",ATTRS{serial}=="0002", MODE:="0660", GROUP:="dialout", SYMLINK+="wheeltec_controller"' >/etc/udev/rules.d/wheeltec_controller.rules
#CH9102, with the matching driver installed serial 0002 set alias to wheeltec_controller
echo  'KERNEL=="ttyCH343USB*", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d4",ATTRS{serial}=="0002", MODE:="0660", GROUP:="dialout", SYMLINK+="wheeltec_controller"' >/etc/udev/rules.d/wheeltec_controller2.rules
#CH9102, without the matching driver installed serial 0002 set alias to wheeltec_controller
echo  'KERNEL=="ttyACM*",      ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d4",ATTRS{serial}=="0002", MODE:="0660", GROUP:="dialout", SYMLINK+="wheeltec_controller"' >/etc/udev/rules.d/wheeltec_controller3.rules

#CP2102 serial 0001 set alias to wheeltec_lidar
echo  'KERNEL=="ttyUSB*",      ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60",ATTRS{serial}=="0001", MODE:="0660", GROUP:="dialout", SYMLINK+="wheeltec_lidar"' >/etc/udev/rules.d/wheeltec_lidar.rules
#CH9102, with the matching driver installed serial 0001 set alias to wheeltec_lidar
echo  'KERNEL=="ttyCH343USB*", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d4",ATTRS{serial}=="0001", MODE:="0660", GROUP:="dialout", SYMLINK+="wheeltec_lidar"' >/etc/udev/rules.d/wheeltec_lidar2.rules
#CH9102, without the matching driver installed serial 0001 set alias to wheeltec_lidar
echo  'KERNEL=="ttyACM*",      ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d4",ATTRS{serial}=="0001", MODE:="0660", GROUP:="dialout", SYMLINK+="wheeltec_lidar"' >/etc/udev/rules.d/wheeltec_lidar3.rules

#CP2102 serial 0010 set alias to wheeltec_lidar2
echo  'KERNEL=="ttyUSB*",      ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60",ATTRS{serial}=="0010", MODE:="0660", GROUP:="dialout", SYMLINK+="wheeltec_lidar2"' >/etc/udev/rules.d/wheeltec_lidar4.rules
#CH9102, with the matching driver installed serial 0001 set alias to wheeltec_lidar2
echo  'KERNEL=="ttyCH343USB*", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d4",ATTRS{serial}=="0010", MODE:="0660", GROUP:="dialout", SYMLINK+="wheeltec_lidar2"' >/etc/udev/rules.d/wheeltec_lidar5.rules
#CH9102, without the matching driver installed serial 0001 set alias to wheeltec_lidar2
echo  'KERNEL=="ttyACM*",      ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d4",ATTRS{serial}=="0010", MODE:="0660", GROUP:="dialout", SYMLINK+="wheeltec_lidar2"' >/etc/udev/rules.d/wheeltec_lidar6.rules

#CP2102 serial 0003 set alias to wheeltec_FDI_IMU_GNSS
echo  'KERNEL=="ttyUSB*",      ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60",ATTRS{serial}=="0003", MODE:="0660", GROUP:="dialout", SYMLINK+="wheeltec_FDI_IMU_GNSS"' >/etc/udev/rules.d/wheeltec_fdi_imu_gnss.rules
#CH9102, with the matching driver installed serial 0003 set alias to wheeltec_FDI_IMU_GNSS
echo  'KERNEL=="ttyCH343USB*", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d4",ATTRS{serial}=="0003", MODE:="0660", GROUP:="dialout", SYMLINK+="wheeltec_FDI_IMU_GNSS"' >/etc/udev/rules.d/wheeltec_fdi_imu_gnss2.rules
#CH9102, without the matching driver installed serial 0003 set alias to wheeltec_FDI_IMU_GNSS
echo  'KERNEL=="ttyACM*",      ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d4",ATTRS{serial}=="0003", MODE:="0660", GROUP:="dialout", SYMLINK+="wheeltec_FDI_IMU_GNSS"' >/etc/udev/rules.d/wheeltec_fdi_imu_gnss3.rules

#CP2102 serial 0003 set alias to wheeltec_IMU
echo  'KERNEL=="ttyUSB*",      ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60",ATTRS{serial}=="0003", MODE:="0660", GROUP:="dialout", SYMLINK+="wheeltec_IMU"' >/etc/udev/rules.d/wheeltec_imu.rules
#CH9102 , use CH343 when the driver is installed
echo  'KERNEL=="ttyCH343USB*", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d4", ATTRS{serial}=="0003", MODE:="0660", GROUP:="dialout", SYMLINK+="wheeltec_IMU"' >/etc/udev/rules.d/wheeltec_imu_343.rules
#CH9102  when the driver is not installed
echo  'KERNEL=="ttyACM*",      ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d4", ATTRS{serial}=="0003", MODE:="0660", GROUP:="dialout", SYMLINK+="wheeltec_IMU"' >/etc/udev/rules.d/wheeltec_imu_ACM.rules

#Add GNSS device rules;  set alias to wheeltec_gnss
echo  'KERNEL=="ttyACM*",      ATTRS{idVendor}=="1546", ATTRS{idProduct}=="01a9", MODE:="0660", GROUP:="dialout", SYMLINK+="wheeltec_gnss"' >/etc/udev/rules.d/wheeltec_gnss.rules
echo  'KERNEL=="ttyUSB*",      ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60",ATTRS{serial}=="0005", MODE:="0660", GROUP:="dialout", SYMLINK+="wheeltec_gnss"' >/etc/udev/rules.d/wheeltec_gps.rules
echo  'KERNEL=="ttyCH343USB*", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d4", ATTRS{serial}=="0005", MODE:="0660", GROUP:="dialout", SYMLINK+="wheeltec_gnss"' >/etc/udev/rules.d/wheeltec_gnss_343.rules
#CH9102, without the matching driver installed serial 0005
echo  'KERNEL=="ttyACM*",      ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d4",ATTRS{serial}=="0005", MODE:="0660", GROUP:="dialout", SYMLINK+="wheeltec_gnss"' >>/etc/udev/rules.d/wheeltec_gnss_343.rules

#CH9102, with the matching driver installed serial 0004 set alias to wheeltec_mic
echo  'KERNEL=="ttyCH343USB*", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d4",ATTRS{serial}=="0004", MODE:="0660", GROUP:="dialout", SYMLINK+="wheeltec_mic"' >/etc/udev/rules.d/wheeltec_mic.rules
#CH9102, without the matching driver installed serial 0004 set alias to wheeltec_mic
echo  'KERNEL=="ttyACM*",      ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d4",ATTRS{serial}=="0004", MODE:="0660", GROUP:="dialout", SYMLINK+="wheeltec_mic"' >>/etc/udev/rules.d/wheeltec_mic.rules
#CH9102, virtual serial port; set alias to wheeltec_mic_virtual
echo 'KERNEL=="ttyACM*",       ATTRS{idVendor}=="2208", ATTRS{idProduct}=="0001",MODE:="0660", GROUP:="dialout", SYMLINK+="wheeltec_mic_virtual"' >>/etc/udev/rules.d/wheeltec_mic.rules
echo 'KERNEL=="ttyCH343USB*",  ATTRS{idVendor}=="2208", ATTRS{idProduct}=="0001",MODE:="0660", GROUP:="dialout", SYMLINK+="wheeltec_mic_virtual"' >>/etc/udev/rules.d/wheeltec_mic.rules

#Add camera device rules
echo  'SUBSYSTEM=="video4linux",ATTR{name}=="GENERAL WEBCAM",ATTR{index}=="0",MODE:="0660",SYMLINK+="RgbCam"' >>/etc/udev/rules.d/camera.rules
echo  'SUBSYSTEM=="video4linux",ATTR{name}=="GENERAL WEBCAM: GENERAL WEBCAM",ATTR{index}=="0",MODE:="0660",SYMLINK+="RgbCam"' >>/etc/udev/rules.d/camera.rules
echo  'SUBSYSTEM=="video4linux",ATTR{name}=="Astra Pro HD Camera: Astra Pro ",ATTR{index}=="0",MODE:="0660",SYMLINK+="Astra_Pro"' >>/etc/udev/rules.d/camera.rules
echo  'SUBSYSTEM=="video4linux",ATTRS{idVendor}=="2bc5" ATTRS{idProduct}=="050e",ATTR{index}=="0",MODE:="0660",SYMLINK+="Astra_Dabai"' >>/etc/udev/rules.d/camera.rules
echo  'SUBSYSTEM=="video4linux",ATTRS{idVendor}=="2bc5" ATTRS{idProduct}=="0511",ATTR{index}=="0",MODE:="0660",SYMLINK+="Astra_Gemini"' >>/etc/udev/rules.d/camera.rules
echo  'SUBSYSTEM=="video4linux",ATTR{name}=="Intel(R) RealSense(TM) Depth Ca",ATTR{index}=="0",MODE:="0660",SYMLINK+="realsense"' >>/etc/udev/rules.d/camera.rules
echo  'SUBSYSTEM=="video4linux",ATTR{name}=="Integrated Webcam: Integrated W",ATTR{index}=="0",MODE:="0660",SYMLINK+="RgbCam"' >>/etc/udev/rules.d/camera.rules

service udev reload
sleep 2
service udev restart
