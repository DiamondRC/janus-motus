# Build the panda driver from the panda-bridge server fork so there's only one register/mmap ABI
SRC_URI:remove = "git://github.com/PandABlocks/PandABlocks-server;branch=main;protocol=https"
SRC_URI:prepend = "git://github.com/DiamondRC/panda-bridge;branch=main;protocol=https "
SRCREV = "ab0bd2f6112566a8d9fec4f3edb8fe52c5f2fafe"
S = "${WORKDIR}/git/panda-server"
