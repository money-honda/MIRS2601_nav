# Pi 5 側。通常はリポジトリ直下の Makefile 経由で呼ばれる。手順は SETUP.README.md
PI4_IP ?= 192.168.50.4
PI5_IP ?= 192.168.50.5
IFACE ?= eth0

# 音関係は make sound <コマンド>。sound が先頭のときだけ下のコマンドが使える。
ifeq ($(firstword $(MAKECMDGOALS)),sound)

.PHONY: sound deps net install status uninstall test

sound:
ifeq ($(MAKECMDGOALS),sound)
	@echo "使い方: make sound deps|net|install|test|status|uninstall"
else
	@:
endif

deps:
	sudo apt install -y pipewire-pulse pulseaudio-utils alsa-utils sound-theme-freedesktop

net:
	-sudo nmcli con delete mirs-lan
	sudo nmcli con add type ethernet ifname $(IFACE) con-name mirs-lan ipv4.method manual ipv4.addresses $(PI5_IP)/24 connection.autoconnect-priority 10
	sudo nmcli con up mirs-lan

install:
	PI4_IP=$(PI4_IP) bash pi5_audio.sh install

test:
	PI4_IP=$(PI4_IP) bash pi5_audio.sh test

status:
	systemctl --user status mirs-audio --no-pager

uninstall:
	systemctl --user disable --now mirs-audio
	-pactl unload-module module-tunnel-sink

endif
