#include "board.h"
#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/stat.h>
extern char _heap_start, _heap_end;
void _init(void){}
void _fini(void){}
void *_sbrk(ptrdiff_t increment) {
    static char *current;
    if(!current)current=&_heap_start;
    if(increment<0 || (uintptr_t)increment>(uintptr_t)(&_heap_end-current)){
        errno=ENOMEM;return (void *)-1;
    }
    char *old=current;current+=increment;return old;
}
int _close(int fd){(void)fd;errno=EBADF;return -1;}
int _fstat(int fd,struct stat *st){(void)fd;st->st_mode=S_IFCHR;return 0;}
int _isatty(int fd){(void)fd;return 1;}
int _lseek(int fd,int ptr,int dir){(void)fd;(void)ptr;(void)dir;return 0;}
int _read(int fd,char *ptr,int len){(void)fd;(void)ptr;(void)len;errno=EIO;return -1;}
int _write(int fd,char *ptr,int len){(void)fd;(void)ptr;(void)len;errno=EIO;return -1;}
int _getpid(void){return 1;}
int _kill(int pid,int sig){(void)pid;(void)sig;errno=EINVAL;return -1;}
void _exit(int status){(void)status;board_panic();}
