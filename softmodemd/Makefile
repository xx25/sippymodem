# softmodemd: one software modem line served over a Unix socket.
# Build the library first (make pjproject-init && make in the repository
# root), then `make -C softmodemd`.
SIPPYMODEM ?= ..
PKG_CONFIG ?= pkg-config
PJ_PC := $(SIPPYMODEM)/.build/pjproject/install/lib/pkgconfig
PJ_LIBS := $(shell PKG_CONFIG_PATH=$(PJ_PC) $(PKG_CONFIG) --static --libs libpjproject 2>/dev/null)

CC ?= cc
CFLAGS ?= -O2 -g
CFLAGS += -std=gnu11 -Wall -Wextra -Werror=format
CPPFLAGS += -I$(SIPPYMODEM)/src

softmodemd: softmodemd.c $(SIPPYMODEM)/src/libsippymodem.a
	@test -n "$(PJ_LIBS)" || { echo "error: libpjproject not found under $(PJ_PC); build sippymodem first" >&2; false; }
	$(CC) $(CPPFLAGS) $(CFLAGS) $(LDFLAGS) -o $@ softmodemd.c $(SIPPYMODEM)/src/libsippymodem.a $(PJ_LIBS) -lm -lpthread

.PHONY: clean
clean:
	rm -f softmodemd
