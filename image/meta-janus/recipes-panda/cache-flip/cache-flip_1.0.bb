# Diagnostic - bench-flip negative control for the LQR cacheability gate.
SUMMARY = "Bench-flip negative control for the LQR cacheability probe"
LICENSE = "CLOSED"

SRC_URI = "file://cache_flip.c"
S = "${WORKDIR}"

# Static so it runs on the board with no runtime deps / loader path fuss.
do_compile() {
    ${CC} ${CFLAGS} -O2 -static -o cache_flip cache_flip.c ${LDFLAGS}
}

do_install() {
    install -d ${D}${bindir}
    install -m 0755 cache_flip ${D}${bindir}/cache_flip
}
