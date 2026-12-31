#!/bin/bash
# Runs real dpkg and offline systemctl with no host state or hardware mounted.
# Usage: bash tests/test_pr2_deb_lifecycle.sh /path/to/hc-teleop-robotic_...deb
set -euo pipefail
deb="$(realpath -- "${1:?Pass the built --service-user niic .deb}")"
[[ -f "$deb" ]] || exit 2
for tool in bwrap fakeroot-sysv faked-sysv dpkg systemctl; do
  command -v "$tool" >/dev/null || { echo "Missing test dependency: $tool" >&2; exit 2; }
done
multiarch="$(dpkg-architecture -qDEB_HOST_MULTIARCH)"
lib64=()
if [[ -d /lib64 ]]; then lib64=(--ro-bind /lib64 /lib64); fi
exec bwrap --die-with-parent --new-session --unshare-all --uid 0 --gid 0 --clearenv \
  --ro-bind /usr/bin /bin --ro-bind /usr/sbin /sbin --ro-bind /usr/lib /usr/lib --ro-bind /usr/share /usr/share \
  "${lib64[@]}" --ro-bind "/lib/$multiarch" "/lib/$multiarch" \
  --proc /proc --dev /dev --tmpfs /tmp --tmpfs /run --tmpfs /var --tmpfs /opt \
  --ro-bind "$deb" /fixtures/current.deb --setenv LANG C.UTF-8 --setenv PATH /usr/bin:/bin:/sbin \
  --setenv FAKEROOTDONTTRYCHOWN 1 --setenv HOME /root \
  /bin/fakeroot-sysv -f /bin/faked-sysv /bin/bash -seu <<'IN_SANDBOX'
set -euo pipefail
umask 022
mkdir -p /home/niic /root /etc/default /var/lib/dpkg /etc/hc-robot /etc/systemd/system /usr/bin /var/log /var/lib/hc-teleop-robotic/robot_overrides/x1-001
echo 'root:x:0:0::/root:/bin/bash' > /etc/passwd
echo 'niic:x:1000:1000::/home/niic:/bin/bash' >> /etc/passwd
echo 'root:x:0:' > /etc/group
ln -s /bin/{systemctl,env,python3,dpkg-deb,dpkg,dpkg-query,sed,tar} /usr/bin/
dpkg --version | head -1
chown 1000:1000 /home/niic
# fakeroot has one mapped UID. Assign synthetic site ownership before the install.
mkdir /home/niic/HC-teleop-config
chown 1000:1000 /home/niic/HC-teleop-config
mkdir -p /tmp/legacy/{DEBIAN,etc/default,lib/systemd/system}
echo 'ROS_DOMAIN_ID=0' >/tmp/legacy/etc/default/hc-teleop
echo '/etc/default/hc-teleop' > /tmp/legacy/DEBIAN/conffiles
echo '[Unit]' >/tmp/legacy/lib/systemd/system/hc-teleop.service
cat >/tmp/legacy/DEBIAN/control <<EOF
Package: hc-teleop-robotic
Version: 1.0
Architecture: $(dpkg --print-architecture)
Description: legacy package
Maintainer: Test <test@example.com>
EOF
dpkg-deb -b /tmp/legacy /tmp/legacy.deb
dpkg -i /tmp/legacy.deb
echo 'ROS_DOMAIN_ID=73' >/etc/default/hc-teleop
echo 'FASTRTPS_DEFAULT_PROFILES_FILE=/etc/hc-robot/shm_profile.xml' >> /etc/default/hc-teleop
echo 'TOKEN=$(touch /tmp/should-never-run)' >>/etc/default/hc-teleop
echo 'HC_CONTROL_CPU=5' >/etc/hc-robot/cpu_topology.env
echo '<profile/>' >/etc/hc-robot/shm_profile.xml
echo 'robot_profiles: {active: x1}' > /var/lib/hc-teleop-robotic/local_state.yaml
echo 'camera: {}' > /var/lib/hc-teleop-robotic/robot_overrides/x1-001/middleware.yaml
chmod 0664 /var/lib/hc-teleop-robotic/local_state.yaml
mkdir -p /home/niic/HC-teleop-config/state
ln -s /var/lib/hc-teleop-robotic/local_state.yaml /home/niic/HC-teleop-config/state/local_state.yaml
chown -R 1000:1000 /var/lib/hc-teleop-robotic
dpkg -i --force-depends /fixtures/current.deb
site=/home/niic/HC-teleop-config
test ! -d /root/HC-teleop-config
test ! -d /HC-teleop-config
test "$(stat -c '%a' "$site/hc-teleop")" = 600
test "$(stat -c '%a' "$site/state")" = 700
test ! -e /tmp/should-never-run
test ! -e /etc/default/hc-teleop
grep 'ROS_DOMAIN_ID=73' "$site/hc-teleop"
cmp /etc/hc-robot/cpu_topology.env "$site/cpu_topology.env"
cmp /etc/hc-robot/shm_profile.xml "$site/shm_profile.xml"
grep -Fx "FASTRTPS_DEFAULT_PROFILES_FILE=$site/shm_profile.xml" "$site/hc-teleop"
test ! -L "$site/state/local_state.yaml"
test "$(stat -c '%a' "$site/state/local_state.yaml")" = 600
test -f "$site/robots/x1/profile.yaml"
test -f "$site/state/local_state.yaml"
test -f "$site/state/robot_overrides/x1-001/middleware.yaml"
test -L /var/lib/hc-teleop-robotic/local_state.yaml
test -f "$site/robots/x1/motion/motion.yaml"
test -f "$site/systemd/hc-teleop.service"
test -f /lib/systemd/system/hc-teleop.service
test ! -L /lib/systemd/system/hc-teleop.service
printf '# site-custom\n' >>"$site/systemd/hc-teleop.service"
printf '# field\n' >>"$site/robots/x1/profile.yaml"
systemctl --root=/ enable hc-teleop.service
systemctl --root=/ is-enabled hc-teleop.service
dpkg -i --force-depends /fixtures/current.deb
grep site-custom "$site/systemd/hc-teleop.service"
grep field "$site/robots/x1/profile.yaml"
grep ROS_DOMAIN_ID=73 "$site/hc-teleop"
test ! -e /etc/systemd/system/hc-teleop.service
! grep -q site-custom /lib/systemd/system/hc-teleop.service
# A change between review and install invalidates the previous authorization.
token="$(hc-teleop-units review | tail -1 | sed 's/.* //')"
printf '# second edit\n' >>"$site/systemd/hc-teleop.service"
if hc-teleop-units apply "$token" > /tmp/changed 2>&1; then exit 1; fi
grep 'digest does not match' /tmp/changed
test ! -e /etc/systemd/system/hc-teleop.service
token="$(hc-teleop-units review | tail -1 | sed 's/.* //')"
hc-teleop-units apply "$token" > /tmp/accepted
cmp "$site/systemd/hc-teleop.service" /etc/systemd/system/hc-teleop.service
test ! -L /etc/systemd/system/hc-teleop.service
printf '# unreviewed edit\n' >>"$site/systemd/hc-teleop.service"
! grep -q 'unreviewed edit' /etc/systemd/system/hc-teleop.service
dpkg --remove hc-teleop-robotic
test -f "$site/hc-teleop"
test ! -e /lib/systemd/system/hc-teleop.service
test ! -e /etc/systemd/system/hc-teleop.service
test ! -L /etc/systemd/system/multi-user.target.wants/hc-teleop.service
dpkg --purge hc-teleop-robotic
test -f "$site/hc-teleop"
test ! -L /etc/default/hc-teleop
echo "HC_DEB_LIFECYCLE_OK"
IN_SANDBOX
