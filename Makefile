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
	ctypesgen -Dbool=int -DSIMULATION_BUILD -D__extension__= -l $(BINDINGS_DIR)/libavionics.so -o $(BINDINGS_DIR)/flight_logic_bindings.py $(INCLUDES) $(FLIGHT_LOGIC_DIR)/flight_logic.h

# ENTRIES
run-static:
	python -m simulation.static

run-static-reference:
	python -m simulation.static --backend reference

run-static-embedded: $(BINDINGS_DIR)/libavionics.so bindings
	python -m simulation.static --backend embedded
# ---------------------------------------------------------
run-live:
	python -m simulation.live

run-live-reference:
	python -m simulation.live --backend reference

run-live-embedded: $(BINDINGS_DIR)/libavionics.so bindings
	python -m simulation.live --backend embedded

clean:
	rm -f $(BINDINGS_DIR)/libavionics.so $(BINDINGS_DIR)/flight_logic_bindings.py

.PHONY: clean