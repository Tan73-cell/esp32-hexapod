set(src_dirs
            LED
            IIC
            PCA9685)

set(include_dirs
            LED
            IIC
            PCA9685)

set(requires
            esp_driver_gpio
            esp_driver_i2c)

idf_component_register(SRC_DIRS ${src_dirs}
                        INCLUDE_DIRS ${include_dirs}
                        REQUIRES ${requires})
component_compile_options(-ffast-math -O3)

