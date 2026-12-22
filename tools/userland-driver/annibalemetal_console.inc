/*
 * The compiler library and Mesa print with plain printf, and in a boot with three Metal
 * clients their "perf" and "rwa" lines could not be told apart. rw_console_init (a
 * constructor) puts a stream in front of stdout that starts each of those lines with
 * "[progname pid] "; this driver's own lines go to the stream behind it with their own prefix.
 * stdio calls the write function with the stream locked, so the line buffer needs no lock.
 */
#include <sys/stat.h>

static FILE *rw_console;
static bool rw_log_verbose;
static bool rw_say_pace;
static void rw_runtime_env(void);

static bool
rw_env_flag_enabled(const char *name)
{
	const char *value = getenv(name);
	return value != NULL && value[0] != '\0' && strcmp(value, "0") != 0;
}

static void
rw_console_refresh_env(void)
{
	rw_log_verbose = rw_env_flag_enabled("ANNIBALE_METAL_LOG_VERBOSE");
	rw_say_pace = rw_env_flag_enabled("ANNIBALE_THUMBS") || rw_env_flag_enabled("ANNIBALE_AIR_DUMP");
}

/* A line written here goes into the kernel log through kern.annibale.say. It replaces the console
 * in a process whose standard output is /dev/null, an ExtensionKit extension such as
 * MercuryPosterExtension, where every line of this driver and of the library was lost. The kernel
 * keeps at most 200 said lines a second, and a ANNIBALE_THUMBS sample prints 33 lines at once, so
 * pacing waits 5 ms per line only when ANNIBALE_THUMBS or ANNIBALE_AIR_DUMP is enabled. */
static int
rw_is_noisy_line(const char *line, size_t length)
{
	while (length > 0 && (line[0] == ' ' || line[0] == '\t')) {
		line++;
		length--;
	}
	if (length >= 9 && (!memcmp(line, "rwa bind:", 9) || !memcmp(line, "rwa draw:", 9) || !memcmp(line, "rwa state", 9) ||
	    !memcmp(line, "ir3q job:", 9)))
		return 1;
	if (length >= 13 && (!memcmp(line, "fd draw calls", 13) || !memcmp(line, "fd draw vbos ", 13)))
		return 1;
	if (!rw_log_verbose && length >= 20 && !memcmp(line, "fd tile ring create:", 20))
		return 1;
	return 0;
}

static int
rw_say_write(void *cookie, const char *bytes, int count)
{
	static char line[256];
	static size_t length;

	(void)cookie;
	for (int i = 0; i < count; i++) {
		if (bytes[i] != '\n')
			line[length++] = bytes[i];
		if (bytes[i] == '\n' || length == sizeof(line) - 1) {
			if (length > 0 && !rw_is_noisy_line(line, length)) {
				sysctlbyname("kern.annibale.say", NULL, NULL, line, length);
				if (rw_say_pace)
					usleep(5000);
			}
			length = 0;
		}
	}
	return count;
}

static int
rw_console_write(void *cookie, const char *bytes, int count)
{
	static char line[1024], who[64];
	static size_t length;

	(void)cookie;
	if (who[0] == '\0')
		snprintf(who, sizeof(who), "[%s %d] ", getprogname(), getpid());
	for (int i = 0; i < count; i++) {
		if (length < sizeof(line) - 1)
			line[length++] = bytes[i];
		if (bytes[i] != '\n' && length < sizeof(line) - 1)
			continue;
		if (!rw_is_noisy_line(line, length)) {
			fputs(who, rw_console);
			fwrite(line, 1, length, rw_console);
			if (line[length - 1] != '\n')
				fputc('\n', rw_console);
			fflush(rw_console);
		}
		length = 0;
	}
	return count;
}

__attribute__((constructor)) static void
rw_console_init(void)
{
	rw_runtime_env();
	rw_console_refresh_env();
	FILE *prefixed = funopen(NULL, NULL, rw_console_write, NULL, NULL);

	if (prefixed == NULL)
		return;
	setvbuf(prefixed, NULL, _IOLBF, 0);
	rw_console = stdout;
	stdout = prefixed;

	struct stat out, null;
	FILE *said;

	if (stat("/dev/null", &null) != 0)
		return;
	if (fstat(STDOUT_FILENO, &out) == 0 && S_ISCHR(out.st_mode) &&
	    out.st_rdev == null.st_rdev && (said = funopen(NULL, NULL, rw_say_write, NULL, NULL)) != NULL) {
		setvbuf(said, NULL, _IOLBF, 0);
		rw_console = said;
	}
	/* Mesa logs to stderr, including the annotated shader ir3_context_error prints before it
	 * aborts the process; in an extension that is /dev/null as well. */
	if (fstat(STDERR_FILENO, &out) == 0 && S_ISCHR(out.st_mode) && out.st_rdev == null.st_rdev)
		stderr = prefixed;
}
