PI ?= $(shell grep -ao 'Raspberry Pi [45]' /proc/device-tree/model 2>/dev/null | grep -o '[45]$$')

# Pi 4 のカメラを Pi 5 の USB カメラのように使う: 両方の Pi で make camera-install(Pi 4 が先)。以後は起動時に自動。
.PHONY: camera-install camera-status camera-uninstall
camera-install:
	bash pi$(PI)/camera-forward/pi$(PI)_camera.sh install
camera-status:
	@if [ "$(PI)" = 5 ]; then systemctl status mirs-pi4-camera --no-pager; ls -l /dev/v4l/by-id; \
	else systemctl --user status mirs-camera --no-pager; fi
camera-uninstall:
	@if [ "$(PI)" = 5 ]; then bash pi5/camera-forward/pi5_camera.sh uninstall; \
	else systemctl --user disable --now mirs-camera; fi

# Pi 4 に挿した LiDAR などを Pi 5 に直接挿したように使う(USB/IP): 両方の Pi で make usb-install(Pi 4 が先)。
.PHONY: usb-install usb-status usb-uninstall
usb-install:
	bash pi$(PI)/usb-forward/pi$(PI)_usb.sh install
usb-status:
	systemctl status mirs-usb --no-pager; usbip $(if $(filter 5,$(PI)),port,list -l)
usb-uninstall:
	bash pi$(PI)/usb-forward/pi$(PI)_usb.sh uninstall
