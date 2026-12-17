#include <mujoco/mujoco.h>
#include <stdio.h>
#include <string.h>

int header_version(void) { return mjVERSION_HEADER; }

// No controller callbacks or state corrections. Identical solver calls, batched logging.
int advance64(const mjModel *m, mjData *d, int n, int a, int b, int a2, int b2,
              double *acc, char *buf, int capacity) {
    int used = 0;
    for (int k=0; k<n; k++) {
        double t=d->time;
        mj_step(m,d);
        if (!k) memcpy(acc,d->qacc,m->nv*sizeof(double));
        int count=0,count2=0;
        double peak=0,peak2=0;
        for (int i=0;i<d->ncon;i++) {
            const mjContact *c=d->contact+i;
            if (c->geom[0]<0 || c->geom[1]<0) continue;
            int x=m->geom_bodyid[c->geom[0]], y=m->geom_bodyid[c->geom[1]];
            if ((x==a2 && y==b2) || (x==b2 && y==a2)) {
                count2++;
                if (-1000*c->dist>peak2) peak2=-1000*c->dist;
            }
            if ((x==a && y==b) || (x==b && y==a)) {
                count++;
                double depth=-1000*c->dist;
                if (depth>peak) peak=depth;
            }
        }
        int size=a2>=0 ? snprintf(buf+used,capacity-used,"%.8f,%d,%.9g,%d,%.9g\n",t,count,peak,count2,peak2) : snprintf(buf+used,capacity-used,"%.8f,%d,%.9g\n",t,count,peak);
        if (size<0 || size>=capacity-used) return -1;
        used+=size;
    }
    return used;
}
