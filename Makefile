# CASTOR workspace commands. Every target is <component>-<target> or a stack-wide one.
#
#   make help

SHELL := /bin/bash
COMPONENTS := vehicle localization planning system
COLCON_TARGETS := build build-pkg test clean list-pkgs source
DEV_COMPOSE := docker compose -f docker/docker-compose.dev.yml
PROD_COMPOSE := docker compose -f docker/docker-compose.prod.yml
# `make stack-up` runs your local builds against the laptop robot.yaml.
STACK_ENV := CASTOR_TAG=$${CASTOR_TAG:-local} CASTOR_ROBOT_CONFIG=$${CASTOR_ROBOT_CONFIG:-$(CURDIR)/docker/robot.laptop.yaml}

.DEFAULT_GOAL := help

.PHONY: help
help:
	@echo "CASTOR workspace"
	@echo ""
	@echo "Inside a component's dev container (repo at /home/ws):"
	@echo "  make <component>-build | -test | -clean | -list-pkgs | -source | -build-pkg PKGS='a b'"
	@echo ""
	@echo "On the host:"
	@echo "  make <component>-dev-image    build castor-<component>:dev"
	@echo "  make <component>-dev-up       start its dev container"
	@echo "  make <component>-dev-shell    shell in it"
	@echo "  make <component>-dev-logs | -dev-down"
	@echo "  make <component>-image        build the runtime image (castor-<component>:local)"
	@echo "  make images                   the four runtime images and castor-setup"
	@echo "  make images-test              colcon tests for all four, then the five images"
	@echo "  make setup-image              castor-setup:local only (setups/ACTIVE and its policy)"
	@echo "  make versions                 which components this branch changes, and which VERSION files to raise"
	@echo "  make stack-up | stack-down | stack-logs | stack-ps"
	@echo "                                the production compose stack on this machine, with"
	@echo "                                local images and docker/robot.laptop.yaml"
	@echo "  make vehicle-px4-msgs         copy PX4's msg/srv into components/vehicle/px4_msgs"
	@echo "  make sim-image                build $(SIM_IMAGE) (Isaac Sim, Isaac Lab, Pegasus, PX4, ROS 2, training)"
	@echo "  make sim-push | sim-pull      publish it to / fetch it from its private GHCR package (docker login ghcr.io first)"
	@echo "  make sim-up | sim-shell | sim-down | sim-gui | sim-px4 | sim-train-smoke | sim-pegasus-ros2 | sim-own"
	@echo ""
	@echo "Components: $(COMPONENTS)"

# ------------------------------------------------------------- colcon, in a dev container
define colcon_rules
.PHONY: $(1)-$(2)
$(1)-$(2):
	@$$(MAKE) --no-print-directory -C components/$(1) $(2)
endef
$(foreach c,$(COMPONENTS),$(foreach t,$(COLCON_TARGETS),$(eval $(call colcon_rules,$(c),$(t)))))

# ------------------------------------------------------------- dev containers, on the host
define dev_rules
.PHONY: $(1)-dev-image $(1)-dev-up $(1)-dev-shell $(1)-dev-logs $(1)-dev-down $(1)-image
$(1)-dev-image:
	docker/build_dev.sh $(1)
$(1)-dev-up:
	$(DEV_COMPOSE) up -d $(1)
$(1)-dev-shell:
	$(DEV_COMPOSE) exec $(1) bash
$(1)-dev-logs:
	$(DEV_COMPOSE) logs -f $(1)
$(1)-dev-down:
	$(DEV_COMPOSE) rm -sf $(1)
$(1)-image:
	docker/build_runtime.sh $(1)
endef
$(foreach c,$(COMPONENTS),$(eval $(call dev_rules,$(c))))

.PHONY: images images-test setup-image versions
versions:
	@docker/changed_components.sh --check
images:
	docker/build_runtime.sh
images-test:
	docker/build_runtime.sh --test
setup-image:
	docker/build_runtime.sh setup

# ------------------------------------------------------------- the production stack, locally
.PHONY: stack-up stack-down stack-logs stack-ps
stack-up:
	$(STACK_ENV) $(PROD_COMPOSE) up -d
stack-down:
	$(STACK_ENV) $(PROD_COMPOSE) down
stack-logs:
	$(STACK_ENV) $(PROD_COMPOSE) logs -f
stack-ps:
	$(STACK_ENV) $(PROD_COMPOSE) ps

# ------------------------------------------------------------- vehicle extras
.PHONY: vehicle-px4-msgs
vehicle-px4-msgs:
	docker/sync_px4_msgs.sh

# ------------------------------------------------------------- simulation (GPU machine only)
# NVIDIA's asset pack is mounted only when it is readable (an unplugged drive must not stop the container).
SIM_ASSET_PACK ?= /mnt/isaac/isaacsim_assets
CASTOR_ASSET_PACK ?= $(shell test -r $(SIM_ASSET_PACK)/Assets 2>/dev/null && echo $(SIM_ASSET_PACK))
export CASTOR_ASSET_PACK
# The one simulation image: built here, pushed to and pulled from its private GHCR package under the same name.
SIM_IMAGE ?= ghcr.io/fyp-uav-entc-22/castor-simulation:latest
export CASTOR_SIM_IMAGE := $(SIM_IMAGE)
SIM_COMPOSE := docker compose -f docker/docker-compose.sim.yml
SIM_EXEC := $(SIM_COMPOSE) exec simulation
MARL_DIR := components/planning/MARL_cooperative_aerial_manipulation_ext
TRAIN_DIR := components/simulation/castor-training
.PHONY: sim-image sim-push sim-pull sim-up sim-shell sim-down sim-gui sim-px4 sim-train-smoke sim-pegasus-ros2 sim-own dds-shm-clean
sim-image:
	docker/build_simulation.sh
# Private package: never make it public (NVIDIA's licence). Pushing needs a token with write:packages.
sim-push:
	docker push $(SIM_IMAGE)
sim-pull:
	docker pull $(SIM_IMAGE)
sim-up:
	$(SIM_COMPOSE) up -d
sim-shell: sim-up
	$(SIM_EXEC) bash; $(MAKE) --no-print-directory sim-own
sim-down:
	-$(MAKE) --no-print-directory sim-own
	$(SIM_COMPOSE) down
sim-gui: sim-up
	@command -v xhost >/dev/null && xhost +local: >/dev/null || echo "xhost not found; the GUI may not be allowed on the display"
	$(SIM_EXEC) /isaac-sim/isaac-sim.sh; $(MAKE) --no-print-directory sim-own
# PX4 SITL, compiled in the simulation container into the PX4 checkout's build/.
sim-px4: sim-up
	$(SIM_EXEC) bash -c 'source /opt/px4-venv/bin/activate && cd components/vehicle/PX4-Autopilot && git config --global --add safe.directory "*" && make px4_sitl_default && make px4_sitl_raptor'; \
	  s=$$?; $(MAKE) --no-print-directory sim-own; exit $$s
# Three MAPPO iterations on the flycrane hover task (about a minute once shaders are cached).
# castor-training's task with setups/ACTIVE's thresholds, 3 iterations (about a minute)
sim-train-smoke: sim-up
	$(SIM_COMPOSE) exec -w /home/ws/$(TRAIN_DIR) -e PYTHONPATH=/home/ws/$(TRAIN_DIR)/source/castor_training simulation \
	  /isaac-sim/python.sh scripts/train.py --task=Castor-S500-PX4-Hover-v0 --setup active --headless --num_envs=8 \
	  --max_iterations=3 --seed=42 --algorithm=MAPPO; \
	  s=$$?; $(MAKE) --no-print-directory sim-own; exit $$s
# stack_sim's simulator: px4_sitl.yaml's rig (else the rig POLICY=<setup>[/<policy>] was trained on, default the
# ACTIVE policy of setups/ACTIVE) on the ground, one disarmed PX4 SITL per drone, until the window closes.
# PX4 i waits for robot i+1's stack (components/simulation/stack_sim/stack_sim.sh up, with the same policy).
# Ground truth on sim/* and, with /clock, in each robot's domain.
# Options: POLICY= (MODEL= still works), RIG=<file> (default: px4_sitl.yaml's rig, payload rig v0.2; a rig the policy was not trained on
# flies with a warning), HEADLESS=1, DURATION=s, PX4_BUILD=px4_sitl_default (default:
# the RAPTOR build), RENDER_EVERY=N (GUI: draw every Nth step, so rendering does not starve the stacks' policy loop
# below its trained rate; try 10-20 if the payload will not lift with the window open), SIM_CPUS=<list> (taskset:
# keep Isaac's main thread off a hybrid CPU's efficiency cores, e.g. 0-15 on an i7-14650HX; lscpu -e shows them).
# NO_PAYLOAD=1: the drones in their formation, no payload or cables (free-flight checks such as the flight tests),
# spread to SPREAD m from the centre (default 2.5: at least 3.5 m apart; the rig's own spacing leaves two drones
# 2.5 m apart, under the flight tests' limits).
# Needs make sim-px4 once.
sim-pegasus-ros2: sim-up
	@[ -n "$(HEADLESS)" ] || { command -v xhost >/dev/null && xhost +local: >/dev/null || echo "xhost not found; the GUI may not be allowed on the display"; }
	$(SIM_EXEC) $(if $(SIM_CPUS),taskset -c $(SIM_CPUS)) /isaac-sim/python.sh components/simulation/stack_sim/stack_sim_pegasus.py --duration $(or $(DURATION),0) \
	  $(if $(or $(POLICY),$(MODEL)),--policy $(or $(POLICY),$(MODEL))) $(if $(RIG),--rig $(RIG)) $(if $(HEADLESS),--headless) \
	  $(if $(RENDER_EVERY),--render-every $(RENDER_EVERY)) \
	  $(if $(PX4_BUILD),--build $(PX4_BUILD)) $(if $(NO_PAYLOAD),--no-payload --set formation.horizontal_distance=$(or $(SPREAD),2.5)); \
	  s=$$?; $(MAKE) --no-print-directory sim-own; exit $$s
# Fast DDS shared-memory segments left in /dev/shm by killed containers (root-owned); only unused ones go.
dds-shm-clean:
	docker run --rm --ipc host --entrypoint bash ghcr.io/fyp-uav-entc-22/castor-system:$(or $(CASTOR_TAG),local) -c 'source /opt/ros/jazzy/setup.bash && fastdds shm clean'
# The container runs as root: give whatever it wrote into the checkout back to you.
sim-own:
	$(SIM_COMPOSE) exec -T simulation find /home/ws -xdev -user 0 -exec chown -h $(shell id -u):$(shell id -g) {} +

# ------------------------------------------------------------- end-to-end tests
.PHONY: test-zenoh test-zenoh-remote
test-zenoh:
	docker/tests/zenoh_bridge_test.sh --local
test-zenoh-remote:
	@[ -n "$(HOST)" ] || { echo "usage: make test-zenoh-remote HOST=user@pi [MULTICAST=1]"; exit 2; }
	docker/tests/zenoh_bridge_test.sh --remote $(HOST) $(if $(MULTICAST),--multicast)
