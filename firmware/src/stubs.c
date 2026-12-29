/* The C library wants these; nothing here uses files. */
#include <sys/stat.h>
int _close(int f);
int _close(int f) { (void)f; return -1; }
int _fstat(int f, struct stat *s);
int _fstat(int f, struct stat *s) { (void)f; s->st_mode = S_IFCHR; return 0; }
int _isatty(int f);
int _isatty(int f) { (void)f; return 1; }
int _lseek(int f, int p, int d);
int _lseek(int f, int p, int d) { (void)f; (void)p; (void)d; return 0; }
int _read(int f, char *p, int n);
int _read(int f, char *p, int n) { (void)f; (void)p; (void)n; return 0; }
int _write(int f, const char *p, int n);
int _write(int f, const char *p, int n) { (void)f; (void)p; return n; }
int _getpid(void);
int _getpid(void) { return 1; }
int _kill(int p, int s);
int _kill(int p, int s) { (void)p; (void)s; return -1; }
