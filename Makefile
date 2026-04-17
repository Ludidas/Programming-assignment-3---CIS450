CC = gcc
CFLAGS = -Wall -Wextra -pthread
TARGET = tc

all: $(TARGET)

$(TARGET): tc.c
	$(CC) $(CFLAGS) -o $(TARGET) tc.c

clean:
	rm -f $(TARGET)

.PHONY: all clean
