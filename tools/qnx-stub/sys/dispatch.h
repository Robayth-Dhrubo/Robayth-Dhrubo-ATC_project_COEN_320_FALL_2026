#ifndef _STUB_DISPATCH_H
#define _STUB_DISPATCH_H
#include <sys/neutrino.h>
typedef struct _dispatch dispatch_t;
typedef struct _name_attach {
    dispatch_t *dpp;
    int chid;
    int mntid;
    int zero[2];
} name_attach_t;
#ifdef __cplusplus
extern "C" {
#endif
name_attach_t *name_attach(dispatch_t *__dpp, const char *__path, unsigned __flags);
int            name_detach(name_attach_t *__attach, unsigned __flags);
int            name_open(const char *__name, int __flags);
int            name_close(int __coid);
#ifdef __cplusplus
}
#endif
#endif
