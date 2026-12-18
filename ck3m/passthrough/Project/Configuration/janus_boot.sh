#!/bin/sh
# janus: run at every project load by pp_startup.txt. The CK3M keeps /root in
# RAM, so janus's ssh key, and the 755 on /root that sshd's StrictModes needs,
# are gone after each boot. This puts them back from the project (on flash).
mkdir -p /root/.ssh
KEY=/var/ftp/usrflash/Project/Configuration/janus_authorized_keys
touch /root/.ssh/authorized_keys
grep -qF "$(cat $KEY)" /root/.ssh/authorized_keys || cat $KEY >> /root/.ssh/authorized_keys
chmod 700 /root/.ssh
chmod 600 /root/.ssh/authorized_keys
chmod 755 /root
