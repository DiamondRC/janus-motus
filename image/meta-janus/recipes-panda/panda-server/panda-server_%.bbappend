# Build the LQR-bridge fork of the server from github.com/DiamondRC/panda-bridge.
# TODO: the fork's URL is fixed here; make it configurable.
#
# meta-panda's file:// entries (CONFIG_server, services, wrappers) and do_install/systemd
SRC_URI:remove = "git://github.com/PandABlocks/PandABlocks-server;branch=main;protocol=https"
SRC_URI:prepend = "git://github.com/DiamondRC/panda-bridge;branch=main;protocol=https "
SRCREV = "6675dcc71e43ba4e6c94278a346bb9eafa1916cd"
S = "${WORKDIR}/git/panda-server"

# Drop docs
# TODO - add proper Myst docs
do_configure:append() {
    sed -i 's/^DEFAULT_TARGETS = .*/DEFAULT_TARGETS = server slow_load/' ${S}/CONFIG
}
do_compile:append() {
    mkdir -p ${S}/build/html
}
