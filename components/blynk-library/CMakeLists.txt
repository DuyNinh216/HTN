# Tự động tìm tất cả các file .cpp và .c trong thư mục src và các thư mục con của nó
file(GLOB_RECURSE srcs "src/*.cpp" "src/*.c")

idf_component_register(SRCS "${srcs}"
                       INCLUDE_DIRS "src"
                       REQUIRES arduino-esp32)