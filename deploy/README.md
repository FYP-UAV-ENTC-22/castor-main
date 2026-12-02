# deploy/ (being retired)

Pis are now set up and updated from the ground station:
[castor-dashboard](https://github.com/FYP-UAV-ENTC-22/castor-dashboard), Fleet page
(set up a Pi, releases, deploy). robot.yaml is documented beside its example in
[components/common/config/](../components/common/config/README.md).

What is left here serves the Pis that still run the old checkout install
(`/opt/castor/src`, `castor-update --tag ...`) until the dashboard's Set up moves them:

| File | Was |
|---|---|
| `pi/install.sh` | one-time setup that cloned castor-main to `/opt/castor/src` |
| `pi/castor-update.sh` | `git pull`, pull `:<tag>` images, restart changed containers |
| `pi/castor-stack.service`, `pi/castor-update.service`, `pi/stack.env.example` | boot start, manual update unit, image tag |
| `robot.ground-station.yaml` | the ground station's own bridge identity |

Once the last of those Pis has moved, this folder is deleted.
