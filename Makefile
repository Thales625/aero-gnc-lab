LIB_DIR := firmware/lib
FLIGHT_LOGIC_DIR := $(LIB_DIR)/flight_logic
BINDINGS_DIR := bindings

SRCS := \
	$(FLIGHT_LOGIC_DIR)/flight_logic.c \
	$(FLIGHT_LOGIC_DIR)/navigation/kalman.c \
	$(FLIGHT_LOGIC_DIR)/control/controller.c \
	$(LIB_DIR)/math_helper/math_helper.c

INCLUDES := \
	-I$(FLIGHT_LOGIC_DIR) \
	-I$(FLIGHT_LOGIC_DIR)/navigation \
	-I$(FLIGHT_LOGIC_DIR)/control \
	-I$(LIB_DIR)/math_helper

$(BINDINGS_DIR)/libavionics.so: $(SRCS)
	gcc -Wall -fPIC -shared -DSIMULATION_BUILD $(INCLUDES) $(SRCS) -o $@

bindings: $(FLIGHT_LOGIC_DIR)/flight_logic.h $(BINDINGS_DIR)/libavionics.so
	ctypesgen -Dbool=int8_t -DSIMULATION_BUILD -D__extension__= -l $(BINDINGS_DIR)/libavionics.so -o $(BINDINGS_DIR)/flight_logic_bindings.py $(INCLUDES) $(FLIGHT_LOGIC_DIR)/flight_logic.h

# ENTRIES
static:
	python -m simulation.static

static-reference:
	python -m simulation.static --backend reference

static-embedded: $(BINDINGS_DIR)/libavionics.so bindings
	python -m simulation.static --backend embedded
# ---------------------------------------------------------
live:
	python -m simulation.live

live-reference:
	python -m simulation.live --backend reference

live-embedded: $(BINDINGS_DIR)/libavionics.so bindings
	python -m simulation.live --backend embedded

clean:
	rm -f $(BINDINGS_DIR)/libavionics.so $(BINDINGS_DIR)/flight_logic_bindings.py

.PHONY: static static-reference static-embedded live live-reference live-embedded clean
