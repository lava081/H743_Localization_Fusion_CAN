#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/stat.h>

extern char _end;
extern char _estack;
static char *heap_end;


int _getpid(void)
{
  return 1;
}

int _kill(int pid, int signal)
{
  (void)pid;
  (void)signal;
  errno = ENOSYS;
  return -1;
}
int _close(int file)
{
  (void)file;
  return -1;
}

int _fstat(int file, struct stat *status)
{
  (void)file;
  status->st_mode = S_IFCHR;
  return 0;
}

int _isatty(int file)
{
  (void)file;
  return 1;
}

int _lseek(int file, int offset, int whence)
{
  (void)file;
  (void)offset;
  (void)whence;
  return 0;
}

int _read(int file, char *buffer, int length)
{
  (void)file;
  (void)buffer;
  (void)length;
  errno = ENOSYS;
  return -1;
}

int _write(int file, const char *buffer, int length)
{
  (void)file;
  (void)buffer;
  return length;
}

void *_sbrk(ptrdiff_t increment)
{
  if (heap_end == NULL) {
    heap_end = &_end;
  }
  char *previous = heap_end;
  char *next = heap_end + increment;
  const uintptr_t heap_floor = (uintptr_t)&_end;
  const uintptr_t heap_ceiling = (uintptr_t)&_estack - 1024U;
  if (((uintptr_t)next < heap_floor) || ((uintptr_t)next >= heap_ceiling)) {
    errno = ENOMEM;
    return (void *)-1;
  }
  heap_end = next;
  return previous;
}
