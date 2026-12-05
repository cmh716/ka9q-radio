
// Version that just runs the commands 'avahi-browse' or 'avahi-publish'
// Using the Avahi API is a nightmare; it's a twisted mess of callbacks between "callbacks", "services", "resolvers", etc.
// March 2024, Phil Karn KA9Q
// Jan 2025 - option to publish through static additions to avahi daemon files /etc/avahi/hosts, /etc/avahi/services
//            note - does not remove such entries yet!
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <string.h>
#include <errno.h>
#include <sys/file.h>
#include <stdbool.h>
#include <ctype.h>
#include <spawn.h>
#include <fcntl.h>
#include <pthread.h>
#include <sys/wait.h>
#include "misc.h"
#include "avahi.h"

#define SERVICES "/etc/avahi/services"
#define HOSTS "/etc/avahi/hosts"

bool Static_avahi;

int avahi_publish_address(char const *dns_name,char const *ip_address_string);
int avahi_publish_service(char const *service_name, char const *service_type, char const *dns_name,int service_port, char const *description, int pid);
static void sanitize_filename(char *name);
static void run(char *const argv[]);
extern char **environ;

int avahi_start(char const *service_name,char const *service_type,int const service_port,char const *dns_name,uint32_t address,char const *description){
  int pid = getpid(); // Advertise the parent's pid, not the child's
  if(Static_avahi){
    // Just put in /etc/avahi/services
    avahi_publish_service(service_name, service_type, dns_name,service_port,description,pid);
  } else { // static = no
    // run "avahi-publish-service --no-fail --host=dns_name service_name
    // service_type service_port description pid=N source=hostname"
    char port_string[16];
    snprintf(port_string,sizeof port_string,"%d",service_port);
    char host_string[300];
    snprintf(host_string,sizeof host_string,"--host=%s",dns_name);
    char pid_string[32];
    snprintf(pid_string,sizeof pid_string,"pid=%d",pid);
    char hostname[sysconf(_SC_HOST_NAME_MAX) + 1];
    if(gethostname(hostname,sizeof hostname) != 0)
      hostname[0] = '\0';
    hostname[sizeof hostname - 1] = '\0';
    char source_string[sizeof hostname + 8];
    snprintf(source_string,sizeof source_string,"source=%s",hostname);
    char *const argv[] = {"avahi-publish-service","--no-fail",host_string,(char *)service_name,(char *)service_type,
			  port_string,(char *)description,pid_string,source_string,NULL};
    run(argv);
  }
  if(address != 0){
    char ip_address_string[16];
    snprintf(ip_address_string,sizeof ip_address_string,"%u.%u.%u.%u",
	     (address >> 24) & 0xff, (address >> 16) & 0xff, (address >> 8) & 0xff, address & 0xff);
    if(Static_avahi){
      // Just put in /etc/avahi/hosts
      avahi_publish_address(dns_name,ip_address_string);
    } else {
      // run "avahi-publish-address --no-fail dns_name address"
      char *const argv[] = {"avahi-publish-address","--no-fail",(char *)dns_name,ip_address_string,NULL};
      run(argv);
    }
  }
  return 0;
}

// A publisher's output, logged a whole line at a time with its name (its
// stdout and stderr were radiod's, and its writes spliced into radiod's
// lines); at its end (it exited: the pipe closed) it's reaped, that pid only
// (sig_gen's popen() child is pclose()'s to wait for)
struct publisher {
  pid_t pid;
  int fd;
  char name[32];
};
static void *publisher_output(void *arg){
  struct publisher * const p = arg;
  pthread_setname("avahi-out");
  FILE * const f = fdopen(p->fd,"r");
  if(f != NULL){
    char line[512];
    while(fgets(line,sizeof line,f) != NULL){
      size_t const n = strcspn(line,"\n");
      line[n] = '\0';
      fprintf(stderr,"%s: %s\n",p->name,line); // (one call: one line)
    }
    fclose(f);
  } else
    close(p->fd);
  waitpid(p->pid,NULL,0);
  free(p);
  return NULL;
}

// Start a publisher, logged here. posix_spawnp(), not fork() and exec: radiod
// is threaded, and a forked child ran its code until the exec (allocating,
// writing to the shared stderr, a copy of another thread's part-written log
// line coming out twice or spliced), and on a failed exec went back into
// radiod's start-up as a second radiod. A spawned child runs nothing of ours.
// Its output comes through publisher_output(), which reaps it when it ends
static void run(char *const argv[]){
  flockfile(stderr); // (one line: other threads are logging too)
  fprintf(stderr,"%s",argv[0]);
  for(int i = 1; argv[i] != NULL; i++)
    fprintf(stderr," %s",argv[i]);
  fputc('\n',stderr);
  funlockfile(stderr);
  // Its stdout and stderr a pipe, both ends close-on-exec: no other child
  // (a later publisher, sig_gen's) holds the write end open, so its end is
  // seen when it exits. (dup2 to 1 and 2 in the child clears the flag there)
  int fds[2];
  bool const piped = pipe2(fds,O_CLOEXEC) == 0;
  posix_spawn_file_actions_t actions;
  posix_spawn_file_actions_init(&actions);
  if(piped){
    posix_spawn_file_actions_adddup2(&actions,fds[1],STDOUT_FILENO);
    posix_spawn_file_actions_adddup2(&actions,fds[1],STDERR_FILENO);
  }
  pid_t child;
  int const r = posix_spawnp(&child,argv[0],&actions,NULL,argv,environ);
  posix_spawn_file_actions_destroy(&actions);
  if(piped)
    close(fds[1]);
  if(r != 0){
    fprintf(stderr,"can't run %s: %s\n",argv[0],strerror(r));
    if(piped)
      close(fds[0]);
    return;
  }
  if(!piped)
    return; // (no pipe: its output radiod's, and not reaped, as before)
  struct publisher * const p = calloc(1,sizeof *p);
  pthread_t thread;
  if(p != NULL){
    p->pid = child;
    p->fd = fds[0];
    snprintf(p->name,sizeof p->name,"%s",argv[0]);
    if(pthread_create(&thread,NULL,publisher_output,p) == 0){
      pthread_detach(thread);
      return;
    }
    free(p);
  }
  fprintf(stderr,"%s: its output not logged\n",argv[0]);
  close(fds[0]); // (it may then die of SIGPIPE writing: it was only to say something)
}

// Publish service in static avahi directory
int avahi_publish_service(char const *service_name, char const *service_type, char const *dns_name,int service_port, char const *description, int pid){

  char *sanitized_name = strdup(service_name);
  sanitize_filename(sanitized_name);
  char *sanitized_type = strdup(service_type);
  sanitize_filename(sanitized_type);

  char tmp_file[1024];
  snprintf(tmp_file,sizeof(tmp_file),"%s/%s-%s.service.tmp%d",SERVICES,sanitized_name,sanitized_type,pid);
  FILE *fp = fopen(tmp_file,"w"); // Will overwrite if exists
  if(fp == NULL){
    fprintf(stderr,"Can't create %s: %s\n",tmp_file,strerror(errno));
    FREE(sanitized_type);
    FREE(sanitized_name);
    return -1;
  }
  char hostname[sysconf(_SC_HOST_NAME_MAX)];
  gethostname(hostname,sizeof(hostname));

  fputs("<service-group>\n",fp);
  fprintf(fp,"<name>%s</name>\n",service_name);
  fputs("<service protocol=\"ipv4\">\n",fp);
  fprintf(fp,"<host-name>%s</host-name>\n",dns_name);
  fprintf(fp,"<type>%s</type>\n",service_type);
  fprintf(fp,"<port>%d</port>\n",service_port);
  fprintf(fp,"<txt-record>pid=%d</txt-record>\n",pid);
  fprintf(fp,"<txt-record>%s</txt-record>\n",description);
  fprintf(fp,"<txt-record>source=%s</txt-record>\n",hostname);
  fputs("</service>\n",fp);
  fputs("</service-group>\n",fp);
  fclose(fp);
  char service_file[1024];
  snprintf(service_file,sizeof(service_file),"%s/%s-%s.service",SERVICES,sanitized_name,sanitized_type);

  int r = rename(tmp_file,service_file);
  if(r != 0)
    fprintf(stderr,"Can't rename %s to %s: %s\n",
	    tmp_file,service_file,strerror(errno));
  FREE(sanitized_type);
  FREE(sanitized_name);

  return r;
}

// Publish address, host pair in static avahi file

int avahi_publish_address(char const *name,char const *address){
  FILE *fp = fopen(HOSTS,"a+");
  if(fp == NULL){
    fprintf(stderr,"Can't open %s: %s\n",HOSTS,strerror(errno));
    return -1;
  }
  // the lock has to be exclusive even when reading, otherwise there could be double entries
  if(flock(fileno(fp),LOCK_EX) != 0){
    fprintf(stderr,"Can't lock %s: %s\n",HOSTS,strerror(errno));
    fclose(fp);
    return -1;
  }
  rewind(fp); // Start reading at front
  char *buffer = NULL;
  size_t linecap = 0;
  ssize_t linelen;
  while((linelen = getline(&buffer,&linecap,fp)) > 0){
    char *cp;
    if((cp = strchr(buffer,'\n')) != NULL)
      *cp = '\0';
    if(buffer[0] == '#')
      continue;
    char *line = buffer;
    char const *faddr = strsep(&line," \t");
    if(faddr == NULL || line == NULL)
      continue;

    // Skip multiple white space
    while(*line == ' ' || *line == '\t')
      line++;

    char const *fname = line;
    if(fname == NULL || *fname == '\0')
      continue;

    // These are string comparisons so there might be a false mismatch
    // if they're written differently. redo as compares of canonical forms
    // Also, what are the rules about the same names with different addresses
    // and vice versa?
    if(strcmp(name,fname) == 0 && strcmp(address,faddr) == 0){
      // Yes, entry is already present, don't do anything
      flock(fileno(fp),LOCK_UN);
      fclose(fp);
      free(buffer);
      return 0;
    }
  }
  free(buffer);
  // we've read the entire file without a match, so append our record
  // The "a+" open mode means we'll append
  if(fprintf(fp,"%s %s\n",address,name) < 0)
    fprintf(stderr,"Can't append to %s: %s\n",HOSTS,strerror(errno));
  flock(fileno(fp),LOCK_UN); // Upgrade to exclusive lock for writing
  fclose(fp);

  return 0;
}
// Remove problematic characters from an Avahi service file name
static void sanitize_filename(char *name) {
  char *src = name;
  char *dst = name;

  // Trim leading whitespace
  while (isspace((unsigned char)*src))
    src++;

  while (*src) {
    unsigned char c = (unsigned char)*src;
    if (isalnum(c)) {
      *dst++ = c;
    } else if (c == ' ' || c == '_' || c == '-' || c == '@') {
      *dst++ = '-';  // Normalize all to hyphen
    } else if (c == '.') {
      *dst++ = '.';  // Keep dot for extension
    } else {
      // Drop anything else (e.g., control chars, punctuation)
    }
    src++;
  }
  // Trim trailing hyphens or whitespace
  while (dst > name && (dst[-1] == '-' || isspace((unsigned char)dst[-1])))
    dst--;
  *dst = '\0';
}
