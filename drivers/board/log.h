/*
 * What a driver says, where it can be read while the phone runs.
 *
 * The kernel's own log reaches the loader when a run is over, and a run that ends in a reset without
 * a word leaves none. The loader also keeps a log the kernel writes to directly (arch/arm64/kernel/
 * loader_return.c), which it can show during a run. Every kernel printf lands in that log too
 * (subr_log.c's log_putc_locked), so a line goes to printf alone when it may be printed, and straight
 * to the loader's log only where printf may not be used.
 *
 * printf may not be written with interrupts off: the console panics there ("Console I/O from
 * interrupt-disabled context"), which is where a driver is on the way back to the loader.
 */
#ifndef _HAKIOS_LOG_H
#define _HAKIOS_LOG_H

#include <stdarg.h>
#include <libkern/libkern.h>
#include <machine/machine_routines.h>

extern void loader_log_putc(char c);
extern void loader_log_line(const char *line);

/* The line to the kernel's log (which also feeds the loader's) if `kernel_log_too` and interrupts allow,
 * else straight to the loader's log: one copy in each, never two. Returns its length. */
static inline int __printflike(2, 0)
hakios_vsay(bool kernel_log_too, const char *format, va_list list)
{
	char line[400];
	int length = vsnprintf(line, sizeof(line), format, list);

	if (kernel_log_too && ml_get_interrupts_enabled()) {
		printf("%s", line);
	} else {
		/* the whole line under the log's lock (loader_return.c): two callers writing a character at a
		 * time interleaved on the workbench's torch test */
		loader_log_line(line);
	}
	return length;
}

/* To both logs; with interrupts off, to the loader's only. What a driver wants unless it knows better. */
static inline int __printflike(1, 2)
hakios_say(const char *format, ...)
{
	va_list list;
	int length;

	va_start(list, format);
	length = hakios_vsay(ml_get_interrupts_enabled(), format, list);
	va_end(list);
	return length;
}

/*
 * A driver's own say(): to the loader's log, and to the kernel's while `kernel_log_too` holds -- its
 * own rule, as "not on the way back to the loader" (where interrupts are off).
 */
#define HAKIOS_DEFINE_SAY(kernel_log_too)                                       \
	static int __printflike(1, 2)                                           \
	say(const char *format, ...)                                            \
	{                                                                       \
		va_list list;                                                   \
		int length;                                                     \
                                                                                \
		va_start(list, format);                                         \
		length = hakios_vsay((kernel_log_too), format, list);           \
		va_end(list);                                                   \
		return length;                                                  \
	}

#endif /* _HAKIOS_LOG_H */
