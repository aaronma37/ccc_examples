# Generate a C/C++ uint32_t header from a compiled SPIR-V binary (.spv)
file(READ "${SPV_FILE}" HEX_CONTENT HEX)
string(LENGTH "${HEX_CONTENT}" HEX_LEN)
math(EXPR WORD_COUNT "${HEX_LEN} / 8")

set(OUT_TEXT "#pragma once\n#include <cstdint>\n#include <cstddef>\n\n")
string(APPEND OUT_TEXT "static constexpr uint32_t ${VAR_NAME}[] = {\n")

# Convert little-endian 4-byte hex chunks into 0xWWZZYYXX words
string(REGEX REPLACE "([0-9a-f][0-9a-f])([0-9a-f][0-9a-f])([0-9a-f][0-9a-f])([0-9a-f][0-9a-f])" "0x\\4\\3\\2\\1u, " WORDS_STR "${HEX_CONTENT}")
string(APPEND OUT_TEXT "    ${WORDS_STR}\n};\n")
string(APPEND OUT_TEXT "static constexpr size_t ${VAR_NAME}_COUNT = ${WORD_COUNT};\n")

file(WRITE "${OUT_HEADER}" "${OUT_TEXT}")
