.PHONY: help lidar agent map up status save
help:
	@echo 'make up     : LiDAR + ESP32 agent + new-map process (reuse if already running)'
	@echo 'make lidar  : start LiDAR'
	@echo 'make agent  : start ESP32 communication'
	@echo 'make map    : start mapping with initial front along +Y'
	@echo 'make status : show running processes'
	@echo 'make save   : save map and graph with a timestamp'
	@echo 'make reset-map: save, then reset map at the stationary current pose'
lidar agent map guard nav up status save release reset-map:
	@bash tools/mirs-command.sh $@

# Pi-hosted map UI: no PC relay required. Does not start robot motion.
.PHONY: web web-info web-stop web-status
web:
	@systemctl --user start mirs-map-web.service
	@python3 tools/map_web/pi_map_web.py --info
web-info:
	@python3 tools/map_web/pi_map_web.py --info
web-stop:
	@systemctl --user stop mirs-map-web.service
web-status:
	@systemctl --user status mirs-map-web.service --no-pager

.PHONY: approach
approach: up
	@bash ../attention-look-around-20261121/search-only-trial.sh --approach
