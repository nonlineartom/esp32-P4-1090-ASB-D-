idf_component_register(
    SRCS
        "src/librtlsdr.c"
        "src/libusb.c"
        "src/tuner_e4k.c"
        "src/tuner_fc0012.c"
        "src/tuner_fc0013.c"
        "src/tuner_fc2580.c"
        "src/tuner_r82xx.c"
    INCLUDE_DIRS "src"
    REQUIRES usb
)
