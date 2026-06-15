###############################################################################
#  AI159302 - Inverted Pendulum (Fuzzy Logic)
#  Windows NMAKE Build Script
#  Tested with Visual Studio Developer Command Prompt and MinGW-w64
###############################################################################

# Compiler & linker
CXX = g++
CXXFLAGS = -std=c++17 -Wall -O2
LDFLAGS = -lgdi32

# Executable name
TARGET = main.exe

# Source files
SRCS = main.cpp fuzzylogic.cpp graphics.cpp sprites.cpp transform.cpp
OBJS = $(SRCS:.cpp=.o)

# Default build
all: $(TARGET)

###############################################################################
# Linking
###############################################################################
$(TARGET): $(OBJS)
	@echo Linking $(TARGET) ...
	$(CXX) $(OBJS) -o $(TARGET) $(LDFLAGS)
	@echo Build complete!

###############################################################################
# Compilation
###############################################################################
.cpp.o:
	@echo Compiling $< ...
	$(CXX) $(CXXFLAGS) -c $< -o $@

###############################################################################
# Utility targets
###############################################################################
run: all
	@echo Running simulation ...
	./$(TARGET)

clean:
	@echo Cleaning up...
	-del /Q *.o 2>nul
	-del /Q $(TARGET) 2>nul
	@echo Clean complete.

rebuild: clean all

