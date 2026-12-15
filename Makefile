# リポジトリ直下から make sound <コマンド> を実行する。手順は SETUP.README.md
# 接近試験は make approach (このリポジトリのコードで動く)。追加の引数は ARGS="--skip-stress" のように渡す。
# Pi 4 / Pi 5 は機種名から自動判定する。判定できない場合は PI=4 か PI=5 を付ける。
PI ?= $(shell grep -ao 'Raspberry Pi [45]' /proc/device-tree/model 2>/dev/null | grep -o '[45]$$')

ifeq ($(firstword $(MAKECMDGOALS)),sound)

CMDS := deps net install test status uninstall
.PHONY: sound $(CMDS)

sound:
ifeq ($(MAKECMDGOALS),sound)
	@echo "使い方: make sound deps|net|install|test|status|uninstall  (test は Pi 5 のみ)"
else
	@:
endif

$(CMDS):
ifeq ($(filter 4 5,$(PI)),)
	@echo "機種を判定できません。PI=4 か PI=5 を付けてください"; exit 1
else
	@$(MAKE) --no-print-directory -C pi$(PI)/audio-forward sound $@
endif

endif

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

# 停止処理の異常停止を解除する(周囲と原因を確認してから)。ロボットは動かない。
.PHONY: release
release:
	@bash /home/mirs2601/mirs260x_migration/tools/mirs-command.sh release

# HD 台上確認: ガードを安全機構なしの中継(/cmd_vel→/cmd_vel_safe)に置き換える。Ctrl+C で元のガードに戻す。床では使わない。
.PHONY: hd-guard
hd-guard:
	@bash pi5/attention-look-around-20261121/hd-guard.sh

.PHONY: approach
approach:
	@bash pi5/attention-look-around-20261121/search-only-trial.sh --approach $(ARGS)

# 試験(run.py / make approach)を強制終了して、停止指令(速度0)を1回送る。足回り(make up)とガードは止めない。
.PHONY: kill
kill:
	@bash pi5/attention-look-around-20261121/kill.sh
