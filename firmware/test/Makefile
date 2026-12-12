# Host tests: run the firmware against a simulated arena.  make -C firmware/test
CXX ?= g++
CXXFLAGS = -std=c++17 -Wall -Wextra -Werror -g -fsanitize=address,undefined -Isim -I../fruit_harvester
SRC = test_mission.cpp ../fruit_harvester/robot.cpp ../fruit_harvester/colour.cpp ../fruit_harvester/mission.cpp

test: test_mission
	./test_mission

test_mission: $(SRC) $(wildcard ../fruit_harvester/*.h) $(wildcard sim/*.h)
	$(CXX) $(CXXFLAGS) -o $@ $(SRC)

clean:
	rm -f test_mission

.PHONY: test clean
