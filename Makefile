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

# 停止処理の異常停止を解除する(周囲と原因を確認してから)。ロボットは動かない。
.PHONY: release
release:
	@bash /home/mirs2601/mirs260x_migration/tools/mirs-command.sh release

.PHONY: approach
approach:
	@bash pi5/attention-look-around-20261121/search-only-trial.sh --approach $(ARGS)
