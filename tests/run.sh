#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
mkdir -p build-tests
${CXX:-g++} -std=c++14 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -Iinclude -I. -pthread -Wno-address-of-packed-member tests/test_navigation.cpp -o build-tests/test_navigation
./build-tests/test_navigation
${CXX:-g++} -std=c++14 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -Iinclude -I. -pthread -Wno-address-of-packed-member tests/test_alignment_window.cpp -o build-tests/test_alignment_window
./build-tests/test_alignment_window
${CXX:-g++} -std=c++14 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -Iinclude -I. -pthread -Wno-address-of-packed-member tests/test_indoor.cpp -o build-tests/test_indoor
./build-tests/test_indoor
${CXX:-g++} -std=c++14 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -Iinclude -I. -pthread -Wno-address-of-packed-member tests/test_continuity.cpp -o build-tests/test_continuity
./build-tests/test_continuity
${CXX:-g++} -std=c++14 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -pthread -Iinclude -I. -Wno-address-of-packed-member tests/test_session_log.cpp -o build-tests/test_session_log
./build-tests/test_session_log
${CXX:-g++} -std=c++14 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -pthread -Iinclude -I. -Wno-address-of-packed-member tests/test_keepalive.cpp -o build-tests/test_keepalive
./build-tests/test_keepalive
${CXX:-g++} -std=c++14 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -pthread -Iinclude -I. -Wno-address-of-packed-member tests/test_uart.cpp -o build-tests/test_uart
./build-tests/test_uart
${CXX:-g++} -std=c++14 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -pthread -Iinclude -I. -Wno-address-of-packed-member tests/test_readiness.cpp -o build-tests/test_readiness
./build-tests/test_readiness
${CXX:-g++} -std=c++14 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -pthread -Iinclude -I. -Wno-address-of-packed-member tests/test_runfiles.cpp -o build-tests/test_runfiles
./build-tests/test_runfiles
${CXX:-g++} -std=c++14 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -pthread -Iinclude -I. -Wno-address-of-packed-member tests/test_left_only_features.cpp -o build-tests/test_left_only_features
./build-tests/test_left_only_features
