# TCP/IP on the WIZnet chip itself (its TCP offload engine) instead of lwIP.
# Included after mpconfigboard.cmake, so this overrides its MICROPY_PY_LWIP.
set(MICROPY_PY_LWIP 0)
