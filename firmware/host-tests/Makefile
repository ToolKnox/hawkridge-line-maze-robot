# Host unit tests for the line maze firmware logic. Native g++, no board.
# make -C firmware/host-tests              (build output in ./build unless BUILD=<dir> is given)
# MAZE_JSON points at the test maze drawn by cad/test_maze.py (docs/test-maze.json next to firmware/).
BUILD ?= build
CXX ?= g++
MAZE_JSON ?= $(CURDIR)/../../docs/test-maze.json
CXXFLAGS ?= -std=c++11 -Wall -Wextra -Werror -O1 -I../line_maze

all: $(BUILD)/test_maze_logic
	$(BUILD)/test_maze_logic

$(BUILD)/test_maze_logic: test_maze_logic.cpp ../line_maze/maze_logic.h ../line_maze/config.h
	mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -DMAZE_JSON='"$(MAZE_JSON)"' -o $@ test_maze_logic.cpp -lm

clean:
	rm -f $(BUILD)/test_maze_logic

.PHONY: all clean
