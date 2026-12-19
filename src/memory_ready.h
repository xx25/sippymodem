// SPDX-License-Identifier: BSD-3-Clause
#ifndef MEMORY_READY_H
#define MEMORY_READY_H

/*
 * A call must not wait for memory. Left alone, the thread that runs the
 * datapumps takes its memory from the kernel a page at a time, on first use:
 * some 360 pages at once when training begins (each datapump is a block of
 * its own, mapped for the call and unmapped after it), the stack as far as a
 * call nests deeper than the idle loop did, more at the start of data. A page
 * costs microseconds on a machine with memory to spare. On one that is short
 * of it, or whose disk is busy, the kernel first has to find the page, or
 * read back one it had moved to swap while the line was idle: our RTP then
 * leaves tens of milliseconds late, in both directions at once, exactly at a
 * change of phase. Measured on 2026-12-19: 41 ms at the first data bits of a
 * call, 46 and 67 ms at the start of training, and a line idle for a day had
 * a third of its memory in swap.
 *
 * So the memory is paid for before the first call and kept: the heap holds
 * what a call needs and is never handed back, the program, its libraries and
 * their data are brought in whole (a datapump's code and tables are first
 * used in the middle of a call too), the stack of a datapump thread is
 * touched as deep as a call goes, and all of it is locked into RAM where the
 * locked-memory limit allows.
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(__linux__) && defined(__GLIBC__)
#include <malloc.h>
#include <sys/mman.h>
#include <sys/resource.h>
#define MEMORY_READY_SUPPORTED 1
#else
#define MEMORY_READY_SUPPORTED 0
#endif

enum {
	/* A V.90 call's blocks come to under 6 MiB; its stack to under 512 KiB. */
	MEMORY_READY_HEAP_BYTES = 16 * 1024 * 1024,
	MEMORY_READY_STACK_BYTES = 1024 * 1024,
	MEMORY_READY_PAGE_BYTES = 4096,
	MEMORY_READY_MAPPING_LIMIT_BYTES = 256 * 1024 * 1024,
};

static inline void memory_ready_touch(volatile unsigned char *bytes, size_t size)
{
	for (size_t at = 0; at < size; at += MEMORY_READY_PAGE_BYTES)
		bytes[at] = 0;
	if (size != 0)
		bytes[size - 1] = 0;
}

#if MEMORY_READY_SUPPORTED
/* Not declared for a strictly POSIX translation unit. */
extern int madvise(void *address, size_t length, int advice);
/* Linux 5.14. */
#ifndef MADV_POPULATE_READ
#define MADV_POPULATE_READ 22
#endif
#ifndef MADV_POPULATE_WRITE
#define MADV_POPULATE_WRITE 23
#endif

/* Everything mapped so far that can be read: the program, its libraries,
 * their data and the heap. A private writable page is brought in as its own
 * copy, which is what a first write would otherwise have to wait for. The
 * kernel does it or it is left undone: a mapping it refuses (a device, a
 * file that has shrunk, or any at all before Linux 5.14) is not touched by
 * hand, which could fault or write where nothing may be written. False if
 * nothing could be brought in. */
static inline bool memory_ready_mappings(void)
{
	FILE *maps = fopen("/proc/self/maps", "r");
	char line[512];
	bool populated = false;

	if (maps == NULL)
		return false;
	while (fgets(line, sizeof(line), maps) != NULL) {
		unsigned long start, end;
		char access[5];

		/* Nothing of a size no program of ours maps: an address-space
		 * reservation, such as a sanitizer's shadow, is not memory to
		 * bring in. */
		if (sscanf(line, "%lx-%lx %4s", &start, &end, access) != 3 ||
		    access[0] != 'r' || end <= start ||
		    end - start > MEMORY_READY_MAPPING_LIMIT_BYTES ||
		    strstr(line, "[stack") != NULL || strstr(line, "[v") != NULL ||
		    strstr(line, " /dev/") != NULL)
			continue;
		if (madvise((void *)start, end - start,
			    access[1] == 'w' && access[3] == 'p' ?
				    MADV_POPULATE_WRITE : MADV_POPULATE_READ) == 0)
			populated = true;
	}
	fclose(maps);
	return populated;
}
#endif

/* Once, first thing, while the process has one thread: blocks of any size a
 * call asks for come from one heap, already resident, that is never trimmed,
 * and what is mapped so far is brought in. False if part of that could not
 * be done; nothing is lost by it. Where none of this exists (not Linux with
 * glibc) there is nothing to do, and that is not a failure. */
static inline bool memory_ready_prepare(void)
{
#if MEMORY_READY_SUPPORTED
	void *warm;
	bool ready = mallopt(M_ARENA_MAX, 1) != 0;

	/* Above the block that warms the heap, or that block would be a
	 * mapping of its own and go back to the kernel when freed. */
	ready = mallopt(M_MMAP_THRESHOLD, 2 * MEMORY_READY_HEAP_BYTES) != 0 && ready;
	ready = mallopt(M_TRIM_THRESHOLD, 1024 * 1024 * 1024) != 0 && ready;
	warm = malloc(MEMORY_READY_HEAP_BYTES);
	if (warm != NULL)
		memory_ready_touch(warm, MEMORY_READY_HEAP_BYTES);
	else
		ready = false;
	free(warm);
	return memory_ready_mappings() && ready;
#else
	return true;
#endif
}

#if MEMORY_READY_SUPPORTED
#if defined(__GNUC__)
__attribute__((noinline))
#endif
static void memory_ready_stack_touch(void)
{
	volatile unsigned char deep[MEMORY_READY_STACK_BYTES];

	memory_ready_touch(deep, sizeof(deep));
}
#endif

/* At the top of every thread that runs a datapump, the caller's own stack.
 * main_thread: the stack is the process's, which a limit set by the caller
 * of the program bounds (ulimit -s); under four times what would be touched
 * it is left alone rather than run into. A thread made with a stack of its
 * own choosing passes false. */
static inline void memory_ready_stack(bool main_thread)
{
#if MEMORY_READY_SUPPORTED
	struct rlimit limit;

	if (main_thread && (getrlimit(RLIMIT_STACK, &limit) != 0 ||
			    (limit.rlim_cur != RLIM_INFINITY &&
			     limit.rlim_cur < 4u * MEMORY_READY_STACK_BYTES)))
		return;
	memory_ready_stack_touch();
#else
	(void)main_thread;
#endif
}

/* Once the process has its threads: keep in RAM what is resident and what
 * becomes so. With no limit on locked memory, mappings made later are held
 * too; with a limit they are left alone, so that none of them can fail for
 * it. Zero, or the errno of the refusal: ENOMEM is the locked-memory limit
 * (RLIMIT_MEMLOCK, LimitMEMLOCK= in a systemd unit), ENOSYS that the
 * platform has no such lock, which callers need not report. */
static inline int memory_ready_lock(void)
{
#if MEMORY_READY_SUPPORTED && defined(MCL_ONFAULT)
	struct rlimit limit;
	int flags = MCL_CURRENT | MCL_ONFAULT;

	if (getrlimit(RLIMIT_MEMLOCK, &limit) == 0 && limit.rlim_cur == RLIM_INFINITY)
		flags |= MCL_FUTURE;
	return mlockall(flags) == 0 ? 0 : errno;
#else
	return ENOSYS;
#endif
}

#endif /* MEMORY_READY_H */
