# tvh-decap-air: the receivers of a software defined radio (DAB, FM, AM) as a
# plugin of tvh-decap. It needs the headers of tvh-decap (pkg-config), and
# libavcodec for the audio of FM and AM stations (without it the plugin has
# DAB only).
# the version of the plugin, as its release is tagged
VERSION := 0.1.0
CXX     ?= c++
OPT     ?= -O2 -g
BUILD   ?= build
DECAP_CFLAGS := $(shell pkg-config --cflags tvh-decap)
PLUGINDIR    ?= $(shell pkg-config --variable=plugindir tvh-decap)
PREFIX       ?= $(shell pkg-config --variable=prefix tvh-decap)

ifeq ($(shell pkg-config --exists libavcodec libavutil && echo yes),yes)
# the headers of that libavcodec first: another FFmpeg in a default
# directory of the compiler (/usr/local) would be taken before them, and
# the encoder refuses to work with a library of another version. Not for
# /usr/include itself (FFmpeg of Alpine): -isystem puts it before the C++
# headers, whose #include_next <math.h> then finds nothing
AV_INCDIR := $(shell pkg-config --variable=includedir libavcodec)
AV_CFLAGS := -DAIR_WITH_AVCODEC $(if $(filter-out /usr/include,$(AV_INCDIR)),-isystem $(AV_INCDIR))
AV_LIBS   := $(shell pkg-config --libs libavcodec libavutil)
endif

# nothing of the plugin is visible but tvh_decap_stages(): another plugin in
# the same process may have code of the same origin (the DAB one has)
CXXFLAGS := $(OPT) -std=c++17 -fPIC -fvisibility=hidden -fvisibility-inlines-hidden \
            -Wall -Wextra -Isrc $(DECAP_CFLAGS) $(AV_CFLAGS)
# symbols the plugin does not bring are an error (not with sanitizers: theirs come at run time)
PLUGIN_LD ?= $(if $(findstring sanitize,$(OPT)),,-Wl,-z,defs)

SRC := $(wildcard src/rx/*.cpp src/ts/*.cpp src/util/*.cpp)
OBJ := $(SRC:src/%.cpp=$(BUILD)/%.o)
HDR := $(wildcard src/*/*.hpp src/*/*.h)
TOOLS := iq2eti fm2wav am2wav
UNITS := test_air_coding test_air_dab test_air_fm test_air_am test_air_gap test_air_scan test_tsni test_ts_muxer test_charsets
# ... and the plugin as a host loads it
TESTS := $(UNITS) test_plugin

all: $(BUILD)/air.so $(TOOLS:%=$(BUILD)/%)

$(BUILD)/%.o: src/%.cpp $(HDR)
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c -o $@ $<

$(BUILD)/libair.a: $(OBJ)
	$(AR) rcs $@ $^

$(BUILD)/air.so: src/plugin.cpp $(BUILD)/libair.a
	$(CXX) $(CXXFLAGS) -shared -o $@ $< $(BUILD)/libair.a $(AV_LIBS) -lm $(PLUGIN_LD)

$(TOOLS:%=$(BUILD)/%): $(BUILD)/%: tools/%.cpp $(BUILD)/libair.a
	$(CXX) $(CXXFLAGS) -o $@ $< $(BUILD)/libair.a $(AV_LIBS) -lm

$(UNITS:%=$(BUILD)/%): $(BUILD)/%: tests/%.cpp $(BUILD)/libair.a
	$(CXX) $(CXXFLAGS) -o $@ $< $(BUILD)/libair.a $(AV_LIBS) -lm
$(BUILD)/test_air_dab: tests/dab_signal.hpp

# (the library too: the signals the test makes)
$(BUILD)/test_plugin: tests/test_plugin.cpp tests/dab_signal.hpp $(BUILD)/air.so $(BUILD)/libair.a
	$(CXX) $(CXXFLAGS) -o $@ $< $(BUILD)/libair.a $(AV_LIBS) -ldl -lm

# The tests of the receivers, with signals made in them. With CASES=<file>
# also chains over recordings (tests/run.sh): they need decap-run of
# tvh-decap, the plugins the chains name beside this one (PLUGINS=<dir>),
# and for comparisons the way before (tests/ref-air.c, built with
# DVBDAB_REF=<prefix of a libdvbdab that still has the receivers>)
check: all $(TESTS:%=$(BUILD)/%) $(if $(DVBDAB_REF),$(BUILD)/ref-air)
	@for t in $(TESTS); do $(BUILD)/$$t > $(BUILD)/$$t.log 2>&1 && echo "ok    $$t" || { echo "FAIL  $$t"; tail -5 $(BUILD)/$$t.log; exit 1; }; done
	$(if $(CASES),tests/run.sh $(BUILD) $(CASES) $(PLUGINS))

ifneq ($(DVBDAB_REF),)
$(BUILD)/ref-air: tests/ref-air.c
	$(CC) $(OPT) -std=gnu11 -Wall -I$(DVBDAB_REF)/include -o $@ $< \
	  $(shell PKG_CONFIG_PATH=$(DVBDAB_REF)/lib/pkgconfig:$$PKG_CONFIG_PATH pkg-config --define-variable=prefix=$(DVBDAB_REF) --libs dvbdab) -lm
endif

install: all
	install -d $(DESTDIR)$(PLUGINDIR) $(DESTDIR)$(PREFIX)/bin
	install -m 755 $(BUILD)/air.so $(DESTDIR)$(PLUGINDIR)/
	install -m 755 $(TOOLS:%=$(BUILD)/%) $(DESTDIR)$(PREFIX)/bin/

clean:
	rm -rf $(BUILD)

.PHONY: all check install clean
