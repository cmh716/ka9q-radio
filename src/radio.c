// This is the core of radiod:
// read and process global config settings
// set up and start hardware and convolver
// Also provides entry points for channel creation and control for commands processed in radio_status.c
// Copyright 2018-2025, Phil Karn, KA9Q
#include <assert.h>
#include <complex.h>
#include <errno.h>
#include <fftw3.h>
#undef I
#include <iniparser/iniparser.h>
#include <limits.h>
#include <math.h>
#include <netinet/in.h>
#include <pthread.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include <stdatomic.h>
#include <arpa/inet.h>

// For SAP/SDP
#include <sys/time.h>
#include <sys/resource.h>
#include <sys/types.h>
#include <dirent.h>
#include <pwd.h>
#include <fcntl.h>
#include <sysexits.h>
#include <ctype.h>
#include "misc.h"
#include "osc.h"
#include "nco.h"
#include "radio.h"
#include "filter.h"
#include "status.h"
#include "avahi.h"
#include "sched.h"
#include "defaults.h"

#include "config_paths.h"

#define DEFAULT_PRESET "am"
#define GLOBAL "global"

#ifndef PKGLIBDIR
#define PKGLIBDIR "/usr/local/lib/ka9q-radio"
#endif

#ifndef STATEDIR
#define STATEDIR "/var/lib/ka9q-radio"
#endif

static int Total_channels;  // updated count
static void *Dl_handle;     // for opening front end driver object modules
static char const *Metadata_dest_string; // DNS name of default multicast group for status/commands
static pthread_t Status_thread;
static dictionary *Configtable; // Configtable file descriptor for iniparser for main radiod config file
static int SAP_enable = false;
static int RTCP_enable = false;
static int Update = DEFAULT_UPDATE;
// Minimum to get reasonable noise level statistics; 1000 * 40 Hz = 40 kHz which seems reasonable
static char Preset_file[PATH_MAX];

char Hostname[256]; // can't use sysconf(_SC_HOST_NAME_MAX) at file scope

struct frontend Frontend = {
  .status_mutex = PTHREAD_MUTEX_INITIALIZER,
  .status_cond = PTHREAD_COND_INITIALIZER,
  .gain_error = NAN, // mark unused unless device writes them
  .phase_error = NAN,
};

pthread_mutex_t Channel_list_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t Freq_mutex = PTHREAD_MUTEX_INITIALIZER;
static int Active_channel_count = 0;

// List of valid config keys in [global] section, for error checking
static char const *Global_keys[] = {
  "advertise",
  "affinity",
  "blocktime",
  "data",
  "dc-cut",
  "description",
  "dns",
  "fft-plan-level",
  "fft-internal-threads",
  "fft-threads",
  "hardware",
  "iface",
  "lifetime",
  "mode-file",
  "mode",
  "overlap",
  "preset",
  "presets-file",
  "prio",
  "ring",
  "rtcp",
  "sap",
  "spectrum-retunes",
  "static",
  "status",
  "tos",
  "ttl",
  "update",
  "verbose",
  "wisdom-file",
  NULL
};
// Table of frequencies to start
struct ftab {
  double f;
  bool valid; // Will be false if mentioned in "except" list
  float tone; // PL/CTCSS tone, if any
  int dcs_code;
  bool dcs_inverted;
};

// Remaining global variables are linked mostly from radio_status.c
// Try to eliminate as many as possible
chan_t Channel_list[Nchannels];
double Blocktime = 0;      // Actual blocktime to give integral blocksize at input sample rate. Starts uninitialized
double User_blocktime = DEFAULT_BLOCKTIME; // User's requested blocktime
// A spectrum channel tuned outside the front end's coverage: retune the
// front end for it (yes), or leave it to show what's there (no, the default:
// a viewer panning a spectrum mustn't move every other channel)
bool Spectrum_retunes = false;
char const *Description; // Set either in [global] or [hardware]
int Overlap = DEFAULT_OVERLAP;
dictionary const *Preset_table;   // Table of presets, usually in /usr/local/share/ka9q-radio/presets.conf. can be const because it's never closed
int Output_fd = -1; // Unconnected socket used for output when ttl > 0
int Output_fd0 = -1; // Unconnected socket used for local loopback when ttl = 0
int Ctl_fd = -1;     // File descriptor for receiving user commands

static long const BILLION = 1000000000;

extern char const *Name;     // owned by main.c
extern bool Affinity;        // owned by sched.c
static int setup_hardware(char const *sname);
static void *process_section(void *p);
static int close_chan(chan_t *chan);
static float get_tone(char const *sname,int i);
static void get_dcs(char const *sname,int i,int *code,bool *inverted);
static int fcompare(void const *ap, void const *bp); // Compare frequencies in table entries
static int tcompare(void const *ap,void const *bp); // Lookup frequency in sorted table
static uint32_t round2(uint32_t v);
static char *ensure_suffix(char const *str, char const *suffix);

// Sections' fixed SSRCs ("ssrc = 461352": the channel's name, "dmr 461352",
// whatever starts first). Read before any section starts and never changed
// after: numbering from a frequency, and voice lanes, pass over them, so only
// their own section takes them (sections start in parallel, lanes later)
#define MAX_FIXED_SSRCS 256
static uint32_t Fixed_ssrcs[MAX_FIXED_SSRCS];
static char const *Fixed_owners[MAX_FIXED_SSRCS]; // its section (the first in the config to give it)
static int Nfixed_ssrcs;
static char const *ssrc_owner(uint32_t ssrc);
static bool parse_ssrc(char const *text,uint32_t *ssrc);
static int valid_frequencies(char const *sname);
static size_t section_frequencies(char const *sname,struct ftab *freq_table,bool quiet);
static chan_t *lookup_or_create(uint32_t ssrc,chan_t const *template,bool fixed_owner);
bool ssrc_fixed(uint32_t ssrc);


// Load the radiod config file, e.g., /etc/radio/radiod@rx888-ka9q-hf.conf
// Called from main(), concatenates sections of config file (if in a directory)
// Processes the [global] section
// calls setup_hardware to process the hardware section,(e.g., [rx888]
// Sets up the input filter with the big FFT
// Calls process_section() to process each receiver channel section
// Returns count of receiver channels to main()
int loadconfig(char const *file){
  assert(file != NULL);
  if(file == NULL || strlen(file) == 0)
    return -1;

  DIR *dirp = NULL;
  struct stat statbuf = {0};
  char dname[PATH_MAX] = {0};
  if(stat(file,&statbuf) == 0){
    switch(statbuf.st_mode & S_IFMT){
    case S_IFREG:
      // primary config file radiod@foo.conf exists and is a regular file; just read it
      fprintf(stderr,"Loading config file %s\n",file);
      Configtable = iniparser_load(file); // Just try to read the primary
      if(Configtable == NULL)
	return -1;
      break;
    case S_IFDIR:
      // It's a directory, read its contents
      fprintf(stderr,"Loading config directory %s\n",file);
      dirp = opendir(file);
      if(dirp == NULL)
	return -1; // give up
      break;
    default:
      fprintf(stderr,"Config file %s exists but is not a regular file or directory\n",file);
      return -1;
    }
  } else {
    // Otherwise append ".d" and see if that's a directory
    snprintf(dname,sizeof(dname),"%s.d",file);
    if(stat(dname,&statbuf) == 0 && (statbuf.st_mode & S_IFMT) == S_IFDIR){
      fprintf(stderr,"Loading config directory %s\n",dname);
      dirp = opendir(dname);
    }
  }
  if(Configtable == NULL){
    if(dirp == NULL){
      fprintf(stderr,"%s Not a valid config file/directory\n",file);
      return -1; // give up
    }
    // Read and sort list of foo.d/*.conf files, merge into temp file
    int const dfd = dirfd(dirp); // this gets used for openat() and fstatat() so don't close dirp right way
    struct dirent const *dp;
    char *subfiles[N_SUBFILES]; // List of subfiles
    size_t sf = 0;
    while ((dp = readdir(dirp)) != NULL && sf < N_SUBFILES) {
      // only consider regular files ending in .conf
      if(strcmp(".conf",dp->d_name + strlen(dp->d_name) - 5) == 0
	 && fstatat(dfd,dp->d_name,&statbuf,0) == 0
	 && (statbuf.st_mode & S_IFMT) == S_IFREG)
	subfiles[sf++] = strdup(dp->d_name);
    }
    if(sf == 0){
      fprintf(stderr,"%s: empty config directory\n",strlen(dname) > 0 ? dname : file);
      closedir(dirp);
      return -1;
    }
    // Don't close dirp just yet, would invalidate dfd
    // Config sections can actually be in any order, but just in case one is split across multiple files...
    qsort(subfiles,sf,sizeof(subfiles[0]),(int (*)(void const *,void const *))strcmp);

    // Concatenate sorted files into temporary copy
    char tempfilename[PATH_MAX];
    strlcpy(tempfilename,"/tmp/radiod-configXXXXXXXX",sizeof(tempfilename));
    int const tfd = mkstemp(tempfilename);
    if(tfd == -1){
      fprintf(stderr,"mkstemp(%s) failed: %s\n",tempfilename,strerror(errno));
      closedir(dirp);
      return -1;
    }
    FILE *tfp = fdopen(tfd,"rw+");
    if(tfp == NULL){
      fprintf(stderr,"Can't create temporary file %s: %s\n",tempfilename,strerror(errno));
      close(tfd);
      (void)closedir(dirp);
      return -1;
    }
    // Concatenate the sub config files in order
    for(size_t i=0; i < sf; i++){
      int const fd = openat(dfd,subfiles[i],O_RDONLY|O_CLOEXEC);
      // There's no "fopenat()"
      if(fd == -1){
	fprintf(stderr,"Can't read config component %s: %s\n",subfiles[i],strerror(errno));
	continue;
      }
      FILE *fp = fdopen(fd,"r");
      if(fp == NULL){
	fprintf(stderr,"fdopen(%d,r) of %s failed: %s\n",fd,subfiles[i],strerror(errno));
	close(fd);
	continue;
      }
      fprintf(tfp,"# %s\n",subfiles[i]); // for debugging
      char *linep = NULL;
      size_t linecap = 0;
      while(getline(&linep,&linecap,fp) >= 0){
	if(fputs(linep,tfp) == EOF){
	  fprintf(stderr,"fputs(%s,%s): %s\n",linep,tempfilename,strerror(errno));
	  break;
	}
      }
      FREE(linep);
      fclose(fp);     fp = NULL;
    }
    // Done with file names and directory
    for(size_t i=0; i < sf; i++)
      FREE(subfiles[i]); // Allocated by strdup()

    (void)closedir(dirp); dirp = NULL;
    fclose(tfp); tfp = NULL; // Also does close(tfd)

    Configtable = iniparser_load(tempfilename);
    unlink(tempfilename); // Done with temp file
  }
  if(Configtable == NULL){
    return -1;
  }
  // Process [global] section entries common to all demodulator blocks
  config_validate_section(stderr,Configtable,GLOBAL,Global_keys,Channel_keys);
  // Description can also be set in hardware section, which will ovewrite this
  Description = config_getstring(Configtable,GLOBAL,"description",Name);
  strlcpy(Frontend.description,Description,sizeof Frontend.description);
  Verbose += config_getint(Configtable,GLOBAL,"verbose",0); // Add to the count of -v's on the command line
  {
    double const bt = fabs(config_getdouble(Configtable,GLOBAL,"blocktime",User_blocktime)); // seconds
    if (isnan(bt) || !isfinite(bt) || bt == 0.0)
      fprintf(stderr, "Block time %lf invalid, default %lf used\n", bt, User_blocktime);
    else
      User_blocktime = bt;
  }
  {
    int const ol = config_getint(Configtable,GLOBAL,"overlap",Overlap);
    if (ol < 2)
      fprintf(stderr, "Overlap %d invalid, default %d used\n", ol, Overlap);
    else
      Overlap = ol;
  }
  N_worker_threads = config_getint(Configtable,GLOBAL,"fft-threads",DEFAULT_FFTW_THREADS); // variable owned by filter.c
  N_internal_threads = config_getint(Configtable,GLOBAL,"fft-internal-threads",DEFAULT_FFTW_INTERNAL_THREADS); // owned by filter.c
  RTCP_enable = config_getboolean(Configtable,GLOBAL,"rtcp",RTCP_enable);
  SAP_enable = config_getboolean(Configtable,GLOBAL,"sap",SAP_enable);
  {
    char const *cp = config_getstring(Configtable,GLOBAL,"fft-plan-level","patient");
    if(strcasecmp(cp,"estimate") == 0){
      FFTW_planning_level = FFTW_ESTIMATE;
    } else if(strcasecmp(cp,"measure") == 0){
      FFTW_planning_level = FFTW_MEASURE;
    } else if(strcasecmp(cp,"patient") == 0){
      FFTW_planning_level = FFTW_PATIENT;
    } else if(strcasecmp(cp,"exhaustive") == 0){
      FFTW_planning_level = FFTW_EXHAUSTIVE;
    } else if(strcasecmp(cp,"wisdom-only") == 0){
      FFTW_planning_level = FFTW_WISDOM_ONLY;
    }
  }
  Update = config_getint(Configtable,GLOBAL,"update",Update);
  int const ttl = config_getint(Configtable,GLOBAL,"ttl",0);
  if(ttl > 0){
    int const ntries = 30;   // wait up to 30 sec
    wait_for_lan(ntries);  // wait for LAN to actually come up, we'll need it
  }
  int const ip_tos = config_getint(Configtable,GLOBAL,"tos",DEFAULT_IP_TOS);
  Static_avahi = config_getboolean(Configtable,GLOBAL,"static",false);
  Spectrum_retunes = config_getboolean(Configtable,GLOBAL,"spectrum-retunes",false);
  Affinity = config_getboolean(Configtable,GLOBAL,"affinity",false);
  bool const use_dns = config_getboolean(Configtable,GLOBAL,"dns",false);
  {
    static char default_wisdom_file[PATH_MAX];
    snprintf(default_wisdom_file,sizeof default_wisdom_file, "%s/%s",STATEDIR,"wisdom");
    Wisdom_file = config_getstring(Configtable,GLOBAL,"wisdom-file",default_wisdom_file);

    // Accept either keyword; "preset" is more descriptive than the old (but still accepted) "mode"
    char const *p = config_getstring(Configtable,GLOBAL,"mode-file","presets.conf");
    p = config_getstring(Configtable,GLOBAL,"presets-file",p);
    dist_path(Preset_file,sizeof(Preset_file),p);
    fprintf(stderr,"Loading presets file %s\n",Preset_file);
    Preset_table = iniparser_load(Preset_file); // Kept open for duration of program, otherwise pointers are invalidated
    config_validate(stderr,Preset_table,Channel_keys,NULL);
    if(Preset_table == NULL){
      fprintf(stderr,"Can't load preset file %s\n",Preset_file);
      exit(EX_CONFIG); // Can't really continue without fixing
    }
  }
  {
    // The area pointed to by returns from config_getstring() is freed and overwritten when the config dictionary is closed
    char const *p = config_getstring(Configtable,GLOBAL,"iface",NULL);
    if(p != NULL){
      // Duplicate it because p will go away when Configtable is closed
      Default_mcast_iface = strdup(p);
    }
  }
  // Form default status dns name
  gethostname(Hostname,sizeof(Hostname));
  // Edit off .domain, .local, etc
  {
    char *cp = strchr(Hostname,'.');
    if(cp != NULL)
      *cp = '\0';
  }
  // Set up status/command stream, global for all receiver channels
  {
    char default_status[strlen(Hostname) + strlen(Name) + 20]; // Enough room for snprintf
    snprintf(default_status,sizeof(default_status),"%s-%s.local",Hostname,Name);
    char const *status = config_getstring(Configtable,GLOBAL,"status",default_status); // Status/command target for all demodulators
    struct in_addr v4;
    struct in6_addr v6;
    if(inet_pton(AF_INET, status, &v4) == 1){ // status = 192.168.1.1 (without .local)
      Metadata_dest_string = strdup(status); // no .local suffix
      struct sockaddr_in *sin = (struct sockaddr_in *)&Frontend.metadata_dest_socket;
      sin->sin_family = AF_INET;
      sin->sin_addr = v4;
      sin->sin_port = htons(DEFAULT_STAT_PORT);
    } else if(inet_pton(AF_INET6, status, &v6) == 1){ // status = 2600:1:2::4 (without .local)
      Metadata_dest_string = strdup(status); // no .local suffix
      struct sockaddr_in6 *sin = (struct sockaddr_in6 *)&Frontend.metadata_dest_socket;
      sin->sin6_family = AF_INET6;
      sin->sin6_addr = v6;
      sin->sin6_port = htons(DEFAULT_STAT_PORT);
    } else {
      Metadata_dest_string = ensure_suffix(status, ".local"); // allocates copy
      if(!use_dns || resolve_mcast(Metadata_dest_string, (struct sockaddr *)&Frontend.metadata_dest_socket, DEFAULT_STAT_PORT,NULL,0,2) != 0){
	// Generate an IPv4 address by hashing the name
	struct sockaddr_in *sin = (struct sockaddr_in *)&Frontend.metadata_dest_socket;
	sin->sin_family = AF_INET;
	sin->sin_addr.s_addr = htonl(make_maddr(Metadata_dest_string));
	sin->sin_port = htons(DEFAULT_STAT_PORT);
	if(use_dns)
	  fprintf(stderr,"Can't resolve status = %s; using a hashed multicast address\n", status);
      }
    }
  }
  /* Set up two output sockets for ttl != 0 and ttl == 0
     The ttl in the [global] section is used for any dynamic
     data channels. It is the default for static data channels unless
     overridden in each section. Note that when a section specifies a
     non-zero TTL, the global setting is actually used so the section TTLs could as well be booleans.
     It's too tedious and not very useful to manage a whole bunch of sockets with arbitrary
     TTLs. 0 and 1 are most useful.
     At the moment, elicited status messages are always sent with TTL > 0 on the status group (check this!)
  */
  Output_fd = output_mcast(&Frontend.metadata_dest_socket, Default_mcast_iface, 1, ip_tos); // non-zero; should we support a user specified value?
  if(Output_fd < 0)
    fprintf(stderr,"can't create output socket(s): %s\n",strerror(errno));

  Output_fd0 = output_mcast(&Frontend.metadata_dest_socket, Default_mcast_iface, 0, ip_tos);
  if(Output_fd0 < 0){
    fprintf(stderr,"can't create output socket(s): %s\n",strerror(errno));

    if(Output_fd < 0 || Output_fd0 < 0)
      exit(EX_TEMPFAIL); // let systemd restart us
  }
  // Set up the hardware early, in case it fails
  const char * const hardware = config_getstring(Configtable,GLOBAL,"hardware",NULL);
  if(hardware == NULL){
    // 'hardware =' now required, no default
    fprintf(stderr,"'hardware = [sectionname]' now required to specify front end configuration\n");
    exit(EX_CONFIG);
  }
  // Look for specified hardware section
  {
    int const nsect = iniparser_getnsec(Configtable);
    int sect;
    for(sect = 0; sect < nsect; sect++){
      char const * const sname = iniparser_getsecname(Configtable,sect);
      if(strcasecmp(sname,hardware) == 0){
	if(setup_hardware(sname) != 0)
	  exit(EX_CONFIG);

	break;
      }
    }
    if(sect == nsect){
      fprintf(stderr,"no hardware section [%s] found, please create it\n",hardware);
      exit(EX_CONFIG);
    }
  }
  // Wait until hardware section has been parsed in case it sets Description
  bool const advertise = config_getboolean(Configtable,GLOBAL,"advertise",true);
  if(advertise){
    // fix this to handle IPv6 too!
    struct sockaddr_in const *sin = (struct sockaddr_in *)&Frontend.metadata_dest_socket;
    if(sin->sin_family == AF_INET){
      uint32_t const addr = ntohl(sin->sin_addr.s_addr);
      // If dns name already exists in the DNS, advertise the service record but not an address record
      char ttlmsg[128];
      snprintf(ttlmsg,sizeof ttlmsg,"TTL=%d",ttl);
      avahi_start(Description,"_ka9q-ctl._udp",DEFAULT_STAT_PORT,
		  Metadata_dest_string,addr,ttlmsg);
    }
  }
  assert(Blocktime != 0);
  N0_alpha = (float) -expm1(-Blocktime / N0_tau);
  assert(N0_alpha > 0.0f && N0_alpha < 1.0f);
  set_defaults(&Template); // Fills in the remaining fields of Template not known at compile/link time
  // (Trying to switch from term "mode" to term "preset" as more descriptive)
  // Load preset first, then load options in global section that may modify them
  char const * p = config_getstring(Configtable,GLOBAL,"preset","am"); // Hopefully "am" is defined in presets.conf
  char const * preset = config_getstring(Configtable,GLOBAL,"mode",p); // Must be specified to create a dynamic channel
  if(preset != NULL){
    if(loadpreset(&Template,Preset_table,preset) != 0)
      fprintf(stderr,"warning: loadpreset(%s,%s) failed\n",Preset_file,preset);
  }
  loadpreset(&Template,Configtable,GLOBAL); // Overwrite with other entries from this section, without overwriting those
  if(Template.advertise){
    char ttlmsg[128];
    snprintf(ttlmsg,sizeof(ttlmsg),"TTL=%d",Template.output.ttl);
    // Advertise dynamic service(s)
    struct sockaddr_in const *sin = (struct sockaddr_in *)&Template.output.dest_socket;
    bool const is_opus = (Template.output.encoding == OPUS || Template.output.encoding == OPUS_VOIP) ?
      true : false;
    avahi_start(Description,
		is_opus ? "_opus._udp" : "_rtp._udp",
		DEFAULT_RTP_PORT,
		Template.output.dest_string,
		ntohl(sin->sin_addr.s_addr),ttlmsg);
  }
  // Process individual demodulator sections in parallel for speed
  int const nsect = iniparser_getnsec(Configtable);
  // Their fixed SSRCs first, held for them (see Fixed_ssrcs)
  // (Only a receiver section that will use it: one started below, with one
  // channel, reckoned as it will be. Any other's would take it from a later
  // section that can)
  for(int sect = 0; sect < nsect; sect++){
    char const * const sname = iniparser_getsecname(Configtable,sect);
    char const * const text = config_getstring(Configtable,sname,"ssrc",NULL);
    uint32_t ssrc;
    if(text == NULL || strcasecmp(sname,GLOBAL) == 0 || strcasecmp(sname,hardware) == 0
       || config_getstring(Configtable,sname,"device",NULL) != NULL
       || config_getboolean(Configtable,sname,"disable",false)
       || valid_frequencies(sname) != 1 || !parse_ssrc(text,&ssrc))
      continue; // (a section misusing it is told so when it starts)
    if(ssrc_fixed(ssrc))
      continue; // the first section's (the others are told so)
    if(Nfixed_ssrcs < MAX_FIXED_SSRCS){
      Fixed_owners[Nfixed_ssrcs] = sname;
      Fixed_ssrcs[Nfixed_ssrcs++] = ssrc;
    } else
      fprintf(stderr,"[%s] more than %d fixed SSRCs: ssrc %u not held for it\n",sname,MAX_FIXED_SSRCS,ssrc);
  }
  pthread_t startup_threads[nsect];
  int nthreads = 0;
  for(int sect = 0; sect < nsect; sect++){
    char const * const sname = iniparser_getsecname(Configtable,sect);

    if(strcasecmp(sname,GLOBAL) == 0)
      continue; // Already processed above
    if(strcasecmp(sname,hardware) == 0)
      continue; // Already processed as a hardware section (possibly without device=)
    if(config_getstring(Configtable,sname,"device",NULL) != NULL)
      continue; // It's a front end configuration, ignore
    if(config_getboolean(Configtable,sname,"disable",false))
      continue; // section is disabled

    pthread_create(&startup_threads[nthreads++],NULL,process_section,(void *)sname);
  }
  // Wait for them all to finish
  for(int sect = 0; sect < nthreads; sect++){
    pthread_join(startup_threads[sect],NULL);
#if 0
    fprintf(stderr,"startup thread %s joined\n",iniparser_getsecname(Configtable,sect));
#endif
  }
  // Same remote socket as status
  Ctl_fd = listen_mcast(NULL,&Frontend.metadata_dest_socket,Default_mcast_iface);
  if(Ctl_fd < 0){
    fprintf(stderr,"can't listen for commands from %s: %s; no control channel is set\n",Metadata_dest_string,strerror(errno));
  } else {
    if(Ctl_fd >= 3)
      pthread_create(&Status_thread,NULL,radio_status,NULL);
  }
  // Don't do 'iniparser_freedict(Configtable)' as string lookups can point to internal allocated storage
  if(Ctl_fd == -1 && Total_channels == 0)
    fprintf(stderr,"Warning: no control channel and no static demodulators, radiod won't do anything\n");

  return Total_channels;
}

// Set up the SDR front end hardware
// Process the hardware config section, load driver, have it set up the hardware,
// set up the input half (time -> frequency) half of the fast convolver, and start the front end A/D
// Set up the experimental coherent spur notch filters
static int setup_hardware(char const *sname){
  if(sname == NULL)
   return -1; // Possible?
  char const *device = config_getstring(Configtable,sname,"device",sname);
  {
    // Try to find it dynamically
    char defname[PATH_MAX];
    snprintf(defname,sizeof(defname),"%s/%s.so",PKGLIBDIR,device);
    char const *dlname = config_getstring(Configtable,device,"library",defname);
    if(dlname == NULL){
      fprintf(stderr,"No dynamic library specified for device %s\n",device);
      return -1;
    }
    fprintf(stderr,"Dynamically loading %s hardware driver from %s\n",device,dlname);
    // Do not close! Must remain open for symbols to be valid
    Dl_handle = dlopen(dlname,RTLD_GLOBAL|RTLD_NOW);
    if(Dl_handle == NULL){
      char *error = dlerror();
      fprintf(stderr,"Error loading %s to handle device %s: %s\n",dlname,device,error);
      return -1;
    }
    char symname[128];
    char *error = NULL;
    snprintf(symname,sizeof(symname),"%s_setup",device);
    Frontend.setup = dlsym(Dl_handle,symname);
    if((error = dlerror()) != NULL){
      fprintf(stderr,"error: symbol %s not found in %s for %s: %s\n",symname,dlname,device,error);
      dlclose(Dl_handle);
      return -1;
    }
    snprintf(symname,sizeof(symname),"%s_startup",device);
    Frontend.start = dlsym(Dl_handle,symname);
    if((error = dlerror()) != NULL){
      fprintf(stderr,"error: symbol %s not found in %s for %s: %s\n",symname,dlname,device,error);
      dlclose(Dl_handle);
      return -1;
    }
    snprintf(symname,sizeof(symname),"%s_shutdown",device);
    Frontend.shutdown = dlsym(Dl_handle,symname);
    if((error = dlerror()) != NULL){
      Frontend.shutdown = NULL;
      if(Verbose)
	fprintf(stderr,"no %s_shutdown symbol: %s\n",device,error);
    }
    snprintf(symname,sizeof(symname),"%s_tune",device);
    Frontend.tune = dlsym(Dl_handle,symname);
    if((error = dlerror()) != NULL){
      // Not fatal, but no tuning possible
      Frontend.tune = NULL;
      fprintf(stderr,"warning: symbol %s not found in %s for %s: %s\n",symname,dlname,device,error);
    }
    // No error checking on these, they're optional
    snprintf(symname,sizeof(symname),"%s_gain",device);
    Frontend.gain = dlsym(Dl_handle,symname);
    if((error = dlerror()) != NULL){
      Frontend.gain = NULL;
      if(Verbose) // Not serious errors
	fprintf(stderr,"no %s_gain symbol: %s\n",device,error);
    }
    snprintf(symname,sizeof(symname),"%s_atten",device);
    Frontend.atten = dlsym(Dl_handle,symname);
    if((error = dlerror()) != NULL){
      Frontend.atten = NULL;
      if(Verbose)
	fprintf(stderr,"no %s_atten symbol: %s\n",device,error);
    }
  }
  int r = (*Frontend.setup)(&Frontend,Configtable,sname);
  if(r != 0){
    fprintf(stderr,"device setup returned %d\n",r);
    return r;
  }

  // Create input filter now that we know the parameters
  // FFT and filter sizes computed from specified block duration and sample rate
  // L = input data block size
  // M = filter impulse response duration
  // N = FFT size = L + M - 1
  // Note: no checking that N is an efficient FFT blocksize; choose your parameters wisely
  assert(Frontend.samprate != 0);
  Frontend.L = lrint(Frontend.samprate * User_blocktime); // Blocktime is in seconds
  Frontend.M = Frontend.L / (Overlap - 1) + 1;
  assert(Frontend.M != 0);
  assert(Frontend.L != 0);
  int const N = Frontend.M + Frontend.L - 1;
  Blocktime = Frontend.L / Frontend.samprate; // True value, must be set early, many things depend on it
  if(fabs(Blocktime / User_blocktime - 1) > 1e-15)
    fprintf(stderr,"Warning: requested block time %.15lg s changed to %.15lg s for integral block size %d at sample rate %lf Hz\n",
	    User_blocktime,Blocktime,Frontend.L,Frontend.samprate);

  N_worker_threads = config_getint(Configtable,GLOBAL,"fft-threads",DEFAULT_FFTW_THREADS); // variable owned by defaults.h
  N_worker_threads = min(N_worker_threads,MAX_ND-1);
  N_worker_threads = max(N_worker_threads,0);
  int nd = config_getint(Configtable,GLOBAL,"ring", DEFAULT_ND); // default to old hardwired value
  if(nd > MAX_ND)
    nd = MAX_ND;
  if(nd < N_worker_threads + 1)
    nd = N_worker_threads + 1;
  assert(nd <= MAX_ND);
  fprintf(stderr,"Block time %.3lf ms, block samples L=%'u, overlap %u (%.1f%%) M-1=%'u samples, forward FFT size N=%'u %s, ring buffers %u, fft threads %u fft internal threads %u\n",
	  1000.*Blocktime,
	  Frontend.L,
	  Overlap, 100.0f / Overlap,
	  Frontend.M-1,
	  N,
	  Frontend.isreal ? "real" : "complex",
	  nd,
	  N_worker_threads,
	  N_internal_threads);
  create_filter_input(&Frontend.in,Frontend.L,Frontend.M, Frontend.isreal ? REAL : COMPLEX, nd);
  if(N_worker_threads == 0)
    Frontend.in.perform_inline = true;
  // Create list of frequency spurs in filter input (experimental)
  Frontend.in.notches = calloc(NSPURS+1,sizeof (struct notch_state));
  struct notch_state *notch = Frontend.in.notches;
  if(notch == NULL){
    fprintf(stderr,"calloc failed in notch filter setup\n");
    return 0;
  }
  // Initialize spur list. MUST leave bin 0 in last entry as sentinel; also doubles as 0 Hz (DC) suppression
  float const alpha = -expm1(-Blocktime / 10.0); //  very slow, 10 sec. Arbitrary, make adaptive.
  for(int i = 0; i < NSPURS; i++){
    int shift;
    double remainder; // Offset from bin center, Hz, e.g, -20 to +20. Or is it -25 to +25?
    int r = compute_tuning(N, Frontend.samprate, &shift, &remainder, Frontend.spurs[i]);
    if(r != 0)
      continue; // Not in range at this sample rate; there may be others after it
    if(shift == 0)
      break; // End of list
    notch->state = 0;
    notch->bin = abs(shift);
    notch->alpha = alpha;
    notch++;
  }
  notch->alpha = alpha; // DC is always last
  return 0;
}

// called by loadconfig() to process one receiver section of a config file
static void keep_lane_template(chan_t *chan,chan_t const *template);
// A section's frequencies: its rasters and freq lists, sorted, those in its
// except lists marked invalid. The one reckoning for its channels and for
// holding its fixed SSRC (quiet: no complaints, its own start makes them).
// Returns how many entries, the invalid included
static size_t section_frequencies(char const *sname,struct ftab *freq_table,bool quiet){
  size_t nchan = 0;
  // Process "raster = start stop step" directive
  // create channels of common type from starting to ending frequency with fixed spacing
  // To work around iniparser's limited line length, we look for multiple keywords
  // "raster", "raster0", "raster1", etc, up to "raster9"
  for(int i = -1; i < 10; i++){
    char fname[10];
    if(i == -1)
      snprintf(fname,sizeof(fname),"raster");
    else
      snprintf(fname,sizeof(fname),"raster%d",i);

    char const * const flist = config_getstring(Configtable,sname,fname,NULL);
    if(flist == NULL)
      continue; // none with this prefix; look for more

    char *flist_copy = strdup(flist);
    char *next = NULL;
    char const *p = strtok_r(flist_copy," \t",&next);
    if(p == NULL)
      goto raster_error;
    double start = parse_frequency(p,true);
    if(start <= 0)
      goto raster_error;

    p = strtok_r(NULL," \t",&next);
    if(p == NULL)
      goto raster_error;
    double stop = parse_frequency(p,true);
    if(stop <= 0)
      goto raster_error;

    p = strtok_r(NULL," \t",&next);
    if(p == NULL)
      goto raster_error;
    double const step = parse_frequency(p,true);
    if(step <= 0)
      goto raster_error;

    // Ensure stop >= start
    if(start > stop){
      double const tmp = start;
      start = stop;
      stop = tmp;
    }
    // (quiet: only which frequencies; the tone and DCS helpers complain)
    float const tone = quiet ? 0 : get_tone(sname,i);
    int dcs_code = 0;
    bool dcs_inverted = false;
    if(!quiet)
      get_dcs(sname,i,&dcs_code,&dcs_inverted);
    // Must use doubles for radio frequencies!
    for(double f = start; f < stop && nchan < Nchannels; f += step){
      freq_table[nchan].valid = true;
      freq_table[nchan].tone = tone;
      freq_table[nchan].dcs_code = dcs_code;
      freq_table[nchan].dcs_inverted = dcs_inverted;
      freq_table[nchan++].f = f;
    }
    FREE(flist_copy);
    continue;
  raster_error:
    if(!quiet)
	  fprintf(stderr,"[%s]: can't parse raster command %s\n",sname,flist);
    FREE(flist_copy);
  }
  // Process freq = and freq[0-9] = directives
  // To work around iniparser's limited line length, we look for multiple keywords
  // "freq", "freq0", "freq1", etc, up to "freq9"
  for(int i = -1; i < 10; i++){
    char fname[10];
    if(i == -1)
      snprintf(fname,sizeof(fname),"freq");
    else
      snprintf(fname,sizeof(fname),"freq%d",i);

    char const * const flist = config_getstring(Configtable,sname,fname,NULL);
    if(flist == NULL)
      continue; // none with this prefix; look for more

    // Parse the frequency list(s)
    char *flist_copy = strdup(flist); // Need writeable copy for strtok
    char *next = NULL;
    for(char const *tok = strtok_r(flist_copy," \t",&next);
	tok != NULL;
	tok = strtok_r(NULL," \t",&next)){

      double const f = parse_frequency(tok,true);
      if(f < 0){
	if(!quiet)
	  fprintf(stderr,"[%s] can't parse frequency %s\n",sname,tok);
	continue;
      }
      float const tone = quiet ? 0 : get_tone(sname,i);
      int dcs_code = 0;
      bool dcs_inverted = false;
      if(!quiet)
	get_dcs(sname,i,&dcs_code,&dcs_inverted);
      if(nchan < Nchannels){
	freq_table[nchan].f = f;
	freq_table[nchan].tone = tone;
	freq_table[nchan].dcs_code = dcs_code;
	freq_table[nchan].dcs_inverted = dcs_inverted;
	freq_table[nchan++].valid = true;
      }
    }
    FREE(flist_copy);
  }
  // Process "except" directive(s) by flagging entries invalid
  // Useful for knocking out specific elements of rasters, e.g., containing spurs
  qsort(freq_table,nchan,sizeof freq_table[0],fcompare); // Sort for binary searching
  for(int i = -1; i < 10; i++){
    char ename[10];
    if(i == -1)
      snprintf(ename,sizeof(ename),"except");
    else
      snprintf(ename,sizeof(ename),"except%d",i);

    char const * const elist = config_getstring(Configtable,sname,ename,NULL);
    if(elist == NULL)
      continue; // none with this prefix; look for more

    // Parse the frequency list(s)
    char *elist_copy = strdup(elist); // Need writeable copy for strtok
    char *next = NULL;
    for(char const *tok = strtok_r(elist_copy," \t",&next);
	tok != NULL;
	tok = strtok_r(NULL," \t",&next)){

      double const f = parse_frequency(tok,true);
      if(f < 0){
	if(!quiet)
	  fprintf(stderr,"[%s] can't parse frequency %s\n",sname,tok);
	continue;
      }
      struct ftab *ftp = bsearch(&f,freq_table,nchan,sizeof freq_table[0],tcompare);
      if(ftp != NULL)
	ftp->valid = false;
    }
    FREE(elist_copy);
  }
  return nchan;
}

static void *process_section(void *arg){
  char const *sname = (char *)arg;
  if(sname == NULL)
    return NULL;

  config_validate_section(stderr,Configtable,sname,Channel_keys,NULL);

  // Set up a template for all channels defined in this section
  // Parameter priority, from high to low:
  // 1. settings in this section
  // 2. a preset in this section, if specified
  // 3. the [global] section: a preset (if any) modified by global settings
  // 4. compiled-in defaults to keep things from blowing up
  chan_t chan_template = Template; // compiled defaults + [global] settings
  char const * p = config_getstring(Configtable,sname,"preset",NULL); // no default here so we'll pick up the global default in Template
  char const * preset = config_getstring(Configtable,sname,"mode",p); // Must be specified to create a dynamic channel
  if(preset != NULL){
    if(loadpreset(&chan_template,Preset_table,preset) != 0)
      fprintf(stderr,"warning: loadpreset(%s,%s) failed\n",Preset_file,preset);
  }
  loadpreset(&chan_template,Configtable,sname);
  struct sockaddr_in *sock = (struct sockaddr_in *)&chan_template.output.dest_socket;

  if(chan_template.advertise && sock->sin_family == AF_INET) {
    char ttlmsg[128];
    snprintf(ttlmsg,sizeof ttlmsg,"TTL=%d",chan_template.output.ttl);
    char const *cp = config2_getstring(Configtable,Configtable,GLOBAL,sname,"encoding","s16be");
    bool const is_opus = (strcasecmp(cp,"opus") == 0 || strcasecmp(cp,"opus-voip") == 0) ?
      true : false;
    avahi_start(sname,
		is_opus ? "_opus._udp" : "_rtp._udp",
		DEFAULT_RTP_PORT,
		chan_template.output.dest_string,
		ntohl(sock->sin_addr.s_addr),ttlmsg);
  }
  // Set up output stream (data + status)
  // data stream is shared by all channels in this section
  // Now also used for per-channel status/control, with different port number
  chan_template.status.dest_socket = chan_template.output.dest_socket;
  setport(&chan_template.status.dest_socket,DEFAULT_STAT_PORT);
  char const *iface = NULL;
  if(chan_template.output.ttl != 0){
    // Override global defaults
    iface = config_getstring(Configtable,sname,"iface",Default_mcast_iface);
    join_group(Output_fd,NULL,(struct sockaddr *)&chan_template.output.dest_socket,iface);
  }
  // No need to also join group for status socket, since the IP addresses are the same

  int section_chans = 0; // Count demodulators started in this section
  size_t nchan = 0; // Count of entries in section table, including excluded ones
  struct ftab freq_table[Nchannels] = {0}; // List of frequencies to be started

  nchan = section_frequencies(sname,freq_table,false);
  // ssrc = N: the section's one channel has that SSRC, and so a name that
  // stays the same ("dmr 461352"); without it, its frequency in kHz, the next
  // one up when that's taken (and which of two channels on a frequency gets
  // which can change from start to start)
  uint32_t fixed_ssrc = 0;
  char const * const ssrc_text = config_getstring(Configtable,sname,"ssrc",NULL);
  if(ssrc_text != NULL){
    int valid = 0;
    for(size_t i = 0; i < nchan; i++)
      valid += freq_table[i].valid;
    char const *owner = NULL;
    if(!parse_ssrc(ssrc_text,&fixed_ssrc))
      fprintf(stderr,"[%s] ssrc %s isn't an SSRC (1 to 4294967294): numbered from the frequency\n",sname,ssrc_text);
    else if(valid != 1){
      fprintf(stderr,"[%s] ssrc = is for a section of one frequency (it has %d): numbered from the frequency\n",sname,valid);
      fixed_ssrc = 0;
    } else if((owner = ssrc_owner(fixed_ssrc)) == NULL || strcmp(owner,sname) != 0){
      if(owner != NULL)
	fprintf(stderr,"[%s] ssrc %u is [%s]'s (earlier in the config): numbered from the frequency\n",sname,fixed_ssrc,owner);
      else // (one frequency listed, but more after a raster, say; or over the limit)
	fprintf(stderr,"[%s] ssrc %u not held for it: numbered from the frequency\n",sname,fixed_ssrc);
      fixed_ssrc = 0;
    }
  }
  // Finally spawn the demods from the list
  for(size_t i = 0; i < nchan; i++){
    if(!freq_table[i].valid)
      continue;

    uint32_t ssrc = fixed_ssrc != 0 ? fixed_ssrc : (uint32_t)lrint(freq_table[i].f / 1000.0); // Kilohertz
    chan_t *chan = NULL;
    // Try to create it, incrementing in case of collision (a fixed SSRC: that
    // one only; others' fixed ones passed over)
    int const max_collisions = fixed_ssrc != 0 ? 1 : 100;
    for(int i=0; i < max_collisions; i++,ssrc++){
      if(fixed_ssrc == 0 && ssrc_fixed(ssrc))
	continue; // held for its own section
      chan = lookup_or_create(ssrc,&chan_template,fixed_ssrc != 0); // this locks the entry if successful
      if(chan == NULL && errno == EBUSY)
	continue; // being made by another thread: the next
      if(chan == NULL){
	fprintf(stderr,"Out of channels! Can't create ssrc %u\n",ssrc);
	goto giveup;
      } else if(chan->state == CHANNEL_STARTING)
	break; // Got one
      pthread_mutex_unlock(&chan->status.lock); // Already exists, let it go and try another
      chan = NULL;
    }
    if(chan == NULL){
      // Every SSRC tried is another channel's (or being made): this
      // frequency gets none
      if(fixed_ssrc != 0)
	fprintf(stderr,"[%s] ssrc %u is already another channel's: no channel for %'.3lf Hz\n",sname,fixed_ssrc,freq_table[i].f);
      else
	fprintf(stderr,"[%s] no free SSRC from %u for %'.3lf Hz\n",sname,ssrc - max_collisions,freq_table[i].f);
      continue;
    }
    // Set channel-specific fields
    snprintf(chan->name, sizeof chan->name, "%s %u", demod_name_from_type(chan->demod_type), chan->output.rtp.ssrc);
    chan->fm.tone_freq = freq_table[i].tone;
    chan->fm.dcs_code = freq_table[i].dcs_code;
    chan->fm.dcs_inverted = freq_table[i].dcs_inverted;
    set_freq(chan,freq_table[i].f);
    pthread_mutex_unlock(&chan->status.lock);
    pthread_mutex_lock(&Channel_list_mutex);
    chan->state = CHANNEL_RUNNING;
    pthread_mutex_unlock(&Channel_list_mutex);
    keep_lane_template(chan,&chan_template); // its thread makes its voice lanes from it
    start_demod(chan);
    Total_channels++;
    section_chans++;
    if(SAP_enable){
      // Highly experimental, off by default
      char const sap_dest[] = "224.2.127.254:9875"; // sap.mcast.net
      resolve_mcast(sap_dest,&chan->sap.dest_socket,0,NULL,0,0);
      if(chan_template.output.ttl != 0)
	join_group(Output_fd,NULL,(struct sockaddr *)&chan->sap.dest_socket,iface);
      pthread_create(&chan->sap.thread,NULL,sap_send,chan);
      chan->sap.running = true;
    }
    // RTCP Real Time Control Protocol daemon is optional
    if(RTCP_enable){
      // Set the dest socket to the RTCP port on the output group
      // What messy code just to overwrite a structure field, eh?
      chan->rtcp.dest_socket = chan->output.dest_socket;
      setport(&chan->rtcp.dest_socket,DEFAULT_RTCP_PORT);
      pthread_create(&chan->rtcp.thread,NULL,rtcp_send,chan);
      chan->rtcp.running = true;
    }
  }
 giveup:;
  fprintf(stderr,"[%s] %d channel%s started\n",sname,section_chans,section_chans != 1 ? "s" : "");
  return NULL;
}
// voice-channels: a following control channel (P25, NXDN, DMR) that plays more
// than one call at once keeps its section's settings, to make a channel
// for each call after the first from while its demodulator runs
static void keep_lane_template(chan_t *chan,chan_t const *template){
  chan->p25.lane_template = NULL;
  chan->p25.nlanes = 0;
  if(!chan->p25.follow || chan->p25.voice_channels < 2
     || (chan->demod_type != P25_DEMOD && chan->demod_type != NXDN_DEMOD && chan->demod_type != DMR_DEMOD))
    return;
  chan_t * const t = malloc(sizeof *t);
  if(t == NULL)
    return;
  memcpy(t,template,sizeof *t);
  t->p25.lane_template = NULL;
  chan->p25.lane_template = t;
}

// The demodulator starting: its lane channels, named as it is with -2, -3...
// added, their SSRCs the next free after its own (or those it had: a
// restart as the same follower keeps them). They have no threads: its
// thread sends their audio and status and answers their polls, and closes
// them when it ends and won't follow with lanes again (close_follow_lanes).
// Returns how many there are
int open_follow_lanes(chan_t *chan){
  chan_t const * const template = chan->p25.lane_template;
  int want = chan->p25.voice_channels - 1;
  int const most = (int)(sizeof chan->p25.lanes / sizeof chan->p25.lanes[0]);
  if(template == NULL || want < 0)
    want = 0;
  if(want > most)
    want = most;
  if(chan->p25.nlanes > want){
    close_follow_lanes(chan); // (can't happen: voice-channels is fixed by the config)
  }
  // Those it has stay, SSRCs and all (a restart as the same follower: closed
  // and opened again, a poll could take one in between); only missing ones
  // are made, after the last
  uint32_t ssrc = chan->p25.nlanes > 0 ? chan->p25.lanes[chan->p25.nlanes - 1]->output.rtp.ssrc + 1 : chan->output.rtp.ssrc + 1;
  while(chan->p25.nlanes < want){
    int const k = chan->p25.nlanes;
    chan_t *lane = NULL;
    for(int tries = 0; tries < 100; tries++,ssrc++){
      if(ssrc == 0xffffffffu)
	ssrc = 1; // (0xffffffff is "none", and 0 isn't used: past the top, from 1)
      if(ssrc_fixed(ssrc))
	continue; // a section's own (Fixed_ssrcs)
      lane = lookup_or_create_chan(ssrc,template); // locks it
      if(lane == NULL && errno == EBUSY)
	continue; // being made by another thread: the next
      if(lane == NULL)
	break;
      if(lane->state == CHANNEL_STARTING)
	break; // a new one
      pthread_mutex_unlock(&lane->status.lock);
      lane = NULL;
    }
    if(lane == NULL){
      fprintf(stderr,"%s: no channel for voice lane %d\n",chan->name,k + 2);
      break;
    }
    ssrc++;
    lane->p25.follow = false;
    lane->p25.voice_channels = 1;
    lane->p25.nlanes = 0;
    lane->p25.lane_template = NULL;
    lane->p25.lane_new = true; // its RTP clock is set from its control channel's
    lane->tune.freq = chan->tune.freq; // (where its calls are is in its status as the call's)
    snprintf(lane->name,sizeof lane->name,"%.80s-%d",chan->name,k + 2);
    pthread_mutex_unlock(&lane->status.lock);
    pthread_mutex_lock(&Channel_list_mutex);
    lane->state = CHANNEL_RUNNING;
    pthread_mutex_unlock(&Channel_list_mutex);
    chan->p25.lanes[chan->p25.nlanes++] = lane;
    if(Verbose)
      fprintf(stderr,"%s: voice lane %d on ssrc %u\n",chan->name,k + 2,lane->output.rtp.ssrc);
  }
  return chan->p25.nlanes;
}

// A section's "ssrc =": decimal, 1 to 0xfffffffe (0xffffffff is "none")
static bool parse_ssrc(char const *text,uint32_t *ssrc){
  while(isspace((unsigned char)*text))
    text++;
  if(!isdigit((unsigned char)*text))
    return false; // (strtoul would take a sign)
  char *end = NULL;
  errno = 0;
  unsigned long long const v = strtoull(text,&end,10);
  while(end != NULL && isspace((unsigned char)*end))
    end++;
  if(errno != 0 || end == NULL || *end != '\0' || v == 0 || v >= 0xffffffffULL)
    return false;
  *ssrc = (uint32_t)v;
  return true;
}
// How many channels a section would start: its valid frequencies (see
// section_frequencies)
static int valid_frequencies(char const *sname){
  struct ftab *table = calloc(Nchannels,sizeof *table);
  if(table == NULL)
    return 0;
  size_t const n = section_frequencies(sname,table,true);
  int valid = 0;
  for(size_t i = 0; i < n; i++)
    valid += table[i].valid;
  free(table);
  return valid;
}
// Whether a section holds this SSRC (Fixed_ssrcs: set before any section
// starts, read only after)
bool ssrc_fixed(uint32_t ssrc){
  return ssrc_owner(ssrc) != NULL;
}
static char const *ssrc_owner(uint32_t ssrc){
  for(int i = 0; i < Nfixed_ssrcs; i++)
    if(Fixed_ssrcs[i] == ssrc)
      return Fixed_owners[i];
  return NULL;
}

// Atomically find chan by ssrc, or create and initialize if it doesn't already exist
// ! LOCKS the channel status !
// Not a new one on a section's fixed SSRC (EACCES), but by that section
// (fixed_owner): decided under the list's lock, so a fixed channel closing
// meanwhile can't leave its SSRC to a command's dynamic channel
chan_t *lookup_or_create_chan(uint32_t const ssrc,chan_t const * const template){
  return lookup_or_create(ssrc,template,false);
}
static chan_t *lookup_or_create(uint32_t const ssrc,chan_t const * const template,bool const fixed_owner){
  if(ssrc == 0xffffffffu){
    errno = EINVAL;
    return NULL; // reserved
  }

  pthread_mutex_lock(&Channel_list_mutex); // protect state
  int first_unused = -1;
  for(int i=0; i < Nchannels; i++){
    chan_t * const chan = &Channel_list[i];
    if(chan->state == CHANNEL_IDLE){
      if(first_unused == -1)
	first_unused = i; // Note first unused entry in case we need it
      continue;
    }
    if(chan->state == CHANNEL_RUNNING && chan->output.rtp.ssrc == ssrc){
      // Found existing channel
      pthread_mutex_lock(&chan->status.lock);
      pthread_mutex_unlock(&Channel_list_mutex);
      return chan; // Return locked existing channel
    }
    if(chan->output.rtp.ssrc == ssrc){
      // Being made (or closed) by another thread, which holds its lock and
      // will want this list's: not to be waited for here, nor made twice
      pthread_mutex_unlock(&Channel_list_mutex);
      errno = EBUSY;
      return NULL;
    }
  }
  // Not found
  if(!fixed_owner && ssrc_fixed(ssrc)){
    pthread_mutex_unlock(&Channel_list_mutex);
    errno = EACCES;
    return NULL;
  }
  if(first_unused == -1){
    // table full!
    pthread_mutex_unlock(&Channel_list_mutex);
    errno = ENOSPC;
    return NULL;
  }
  // Use first unused entry
  chan_t * const chan = &Channel_list[first_unused];
  assert(chan->state == CHANNEL_IDLE);
  memcpy(chan,template,sizeof *chan);
  chan->output.rtp.ssrc = ssrc;
  chan->state = CHANNEL_STARTING;
  pthread_mutex_init(&chan->status.lock,NULL);
  pthread_mutex_lock(&chan->status.lock);
  int const c = Active_channel_count++;
  if(c == 0){
    // First channel created, start front end
    assert(Frontend.start != NULL);
    realtime(2 + DEFAULT_PRIO);
    int const r = (*Frontend.start)(&Frontend);
    norealtime();
    if(r != 0)
      fprintf(stderr,"Front end start returned %d\n",r);
  }
  pthread_mutex_unlock(&Channel_list_mutex);
  return chan; // lock on chan->status.lock still held
}
static void *demod_thread(void *p){
  assert(p != NULL);
  chan_t * const chan = (chan_t *)p;
  if(chan == NULL)
    return NULL;

  pthread_detach(pthread_self());

  // Repeatedly invoke appropriate demodulator
  // When a demod exits, the appropriate one is restarted,
  // which can be the same one if demod_type hasn't changed
  // A demod can terminate completely by setting an invalid demod_type and returning
  // Eg, downconvert() does this when a channel lifetime counts down to 0
  int status = 0;
  do {
    snprintf(chan->name, sizeof chan->name, "%s %u", demod_name_from_type(chan->demod_type), chan->output.rtp.ssrc);
    pthread_setname(chan->name);

    if(Verbose > 1)
      fprintf(stderr,"%s starting\n",chan->name);

    assert(Blocktime != 0);
    assert(chan->frontend != NULL);
    {
      // Tie the RTP timestamps to radiod uptime
      // ie, reference RTP timestamp 0 to the first radiod block
      // Use the front end's job count: chan->filter.out doesn't exist yet here (the demod creates it,
      // and delete_filter_output() zeroes it when a demod exits), so its next_jobnum was always 0 and
      // every channel started at the same RTP timestamp regardless of radiod uptime
      uint32_t const first_block = chan->frontend->in.next_jobnum - 1; // radiod starts with jobnum 0
      chan->output.rtp.timestamp = (uint32_t)lrint(first_block * Blocktime * chan->output.samprate);
      if(Verbose > 0)
	fprintf(stderr,"%s starting at FFT jobum %u, preset RTP TS to %u\n",chan->name,first_block,chan->output.rtp.timestamp);
    }
    chan->filter.out.beam = chan->filter.beam;
    if(chan->filter.out.beam)
      set_filter_weights(&chan->filter.out,chan->filter.a_weight,chan->filter.b_weight);

    set_freq(chan,chan->tune.freq); // Retune if necessary to accommodate edge of passband

    switch(chan->demod_type){
    case LINEAR_DEMOD:
      status = demod_linear(p);
      break;
    case FM_DEMOD:
      status = demod_fm(p);
      break;
    case P25_DEMOD:
    case DMR_DEMOD:
    case M17_DEMOD:
    case YSF_DEMOD:
    case DSTAR_DEMOD:
    case NXDN_DEMOD:
    case DIGITAL_DEMOD:
    case LTR_DEMOD:
      status = demod_dv(p);
      break;
    case WFM_DEMOD:
      status = demod_wfm(p);
      break;
    case SPECT_DEMOD:
    case SPECT2_DEMOD: // Same task, output is formatted differently
      status = demod_spectrum(p);
      break;
    case IDLE_DEMOD:
      status = demod_idle(p);
      break;
    default:
      status = -1; // Unknown demod, quit
      break;
    }
    if(Verbose > 1)
      fprintf(stderr,"%s returning\n",chan->name);

    // clean up
    FREE(chan->output.queue);
    chan->output.queue_length = 0;
    if(chan->opus.encoder != NULL){
      opus_encoder_destroy(chan->opus.encoder);
      chan->opus.encoder = NULL;
    }
    delete_filter_output(&chan->filter.out);
    chan->baseband = NULL;
  } while(chan->demod_type != INVALID_DEMOD && status == 0);
  // The channels should already clean up after themselves, but just in case...
  if(Verbose > 1)
    fprintf(stderr,"chan %u exiting\n",chan->output.rtp.ssrc);
  close_chan(chan);
  return NULL;
}
// start demod thread on already-initialized chan structure
int start_demod(chan_t * const chan){
  assert(chan != NULL);
  if(chan == NULL)
    return -1;

  if(Verbose){
    fprintf(stderr,"start_demod: ssrc %u, output %s, demod %s (%d), freq %'.3lf Hz, filter (%'+.0f,%'+.0f) channels %d\n",
	    chan->output.rtp.ssrc, chan->output.dest_string, demod_name_from_type(chan->demod_type),
	    chan->demod_type, chan->tune.freq, chan->filter.min_IF, chan->filter.max_IF, chan->output.channels);
  }
  pthread_create(&chan->demod_thread,NULL,demod_thread,chan);
  return 0;
}
// Idle demod, only processes commands
int demod_idle(void *arg){
  chan_t * const chan = arg;
  assert(chan != NULL);
  if(chan == NULL)
    return -1; // in case asserts are off

  do {
    // We don't call downconvert() so we must decrement the lifetime ourselves
    // and sleep a block time every iteration
    if(chan->lifetime > 0 && --chan->lifetime <= 0){
      // channel timed out
      chan->demod_type = INVALID_DEMOD;  // No demodulator
      if(Verbose > 1)
	fprintf(stderr,"%s timeout\n",chan->name);
      break;
    }
    bool restart_needed = handle_commands(chan);
    response(chan);
    if(restart_needed)
      break; // restart or terminate
    useconds_t const s = (useconds_t)lrint(1e6 * Blocktime);
    usleep(s);
  } while(true);
  if(Verbose > 1)
    fprintf(stderr,"%s returning\n",chan->name);
  return chan->demod_type == INVALID_DEMOD ? -1 : 0;
}
// Clean up a terminating demodulator thread
// Some of this stuff should already be cleaned up, but make sure
static int close_chan(chan_t * const chan){
  assert(chan != NULL && chan->state != CHANNEL_IDLE);
  if(chan == NULL || chan->state == CHANNEL_IDLE)
    return -1;

  pthread_mutex_lock(&Channel_list_mutex);
  assert(chan->state == CHANNEL_RUNNING);
  chan->state = CHANNEL_STOPPING;
  pthread_mutex_unlock(&Channel_list_mutex);
  if(chan->rtcp.running){
    pthread_cancel(chan->rtcp.thread);
    pthread_join(chan->rtcp.thread,NULL);
    chan->rtcp.running = false;
  }
  if(chan->sap.running){
    pthread_cancel(chan->sap.thread);
    pthread_join(chan->sap.thread,NULL);
    chan->sap.running = false;
  }
  pthread_mutex_lock(&Channel_list_mutex);
  pthread_mutex_lock(&chan->status.lock);
  pthread_mutex_unlock(&Channel_list_mutex);

  // no longer flushed during individual demod exit
  for(int i=0; i < CQLEN; i++){
    FREE(chan->commands[i].buffer);
    chan->commands[i].length = 0;
  }
  FREE(chan->spectrum.bin_data);
  FREE(chan->p25.lane_template); // (lanes' own is NULL)
  delete_filter_output(&chan->filter.out);
  // The second filter (CW, ISB) too; the slot is overwritten when it's reused
  delete_filter_output(&chan->filter2.out);
  delete_filter_input(&chan->filter2.in);
  if(chan->opus.encoder != NULL){
    opus_encoder_destroy(chan->opus.encoder);
    chan->opus.encoder = NULL;
  }
  FREE(chan->output.queue);
  chan->output.queue_length = 0;
  pthread_mutex_unlock(&chan->status.lock);
  int const err = pthread_mutex_destroy(&chan->status.lock);
  (void)err;
  assert(err == 0);
  pthread_mutex_lock(&Channel_list_mutex);
  chan->state = CHANNEL_IDLE;
  if(--Active_channel_count == 0 && Frontend.shutdown){
    // No more channels left
    Frontend.shutdown(&Frontend);
  }
  pthread_mutex_unlock(&Channel_list_mutex);
  return 0;
}

// Set receiver frequency
// The new IF is computed here only to determine if the front end needs retuning
// The second LO frequency is actually set when the new front end frequency is
// received back from the front end metadata
double set_freq(chan_t * const chan,double const f){
  assert(chan != NULL);
  if(chan == NULL)
    return NAN;

  assert(!isnan(f));
  chan->tune.freq = f;

  // Tuning to 0 Hz is a special case, don't move front end
  // Essentially disables a chan
  if(f == 0)
    return f;
  // Nor does a spectrum channel, unless spectrum-retunes: one viewer's
  // spectrum mustn't move the hardware under every other channel
  if(!Spectrum_retunes && (chan->demod_type == SPECT_DEMOD || chan->demod_type == SPECT2_DEMOD))
    return f;

  pthread_mutex_lock(&Freq_mutex); // Protect front end tuner
  // Determine new IF
  double new_if = f - Frontend.frequency;

  // Flip sign to convert LO2 frequency to IF carrier frequency
  // Tune an extra kHz to account for front end roundoff
  // Ideally the front end would just round in a preferred direction
  // but it doesn't know where our IF will be so it can't make the right choice
  // Retuning the front end will cause all the other channels to recalculate their own IFs
  // What if the IF is wider than the receiver can supply?
  double const fudge = 1000;
  if(new_if > Frontend.max_IF - chan->filter.max_IF){
    // Retune LO1 as little as possible
    new_if = Frontend.max_IF - chan->filter.max_IF - fudge;
    set_first_LO(chan,f - new_if);
  } else if(new_if < Frontend.min_IF - chan->filter.min_IF){
    // Also retune LO1 as little as possible
    new_if = Frontend.min_IF - chan->filter.min_IF + fudge;
    set_first_LO(chan,f - new_if);
  }
  pthread_mutex_unlock(&Freq_mutex);
  return f;
}

// Set first (front end tuner) oscillator
// Note: single precision floating point is not accurate enough at VHF and above
// chan->first_LO is NOT updated here!
// It is set by incoming status frames so this will take time
double set_first_LO(chan_t const * const chan,double const first_LO){
  assert(chan != NULL && !isnan(first_LO) && isfinite(first_LO));
  if(chan == NULL || isnan(first_LO) || !isfinite(first_LO))
    return NAN;

  double const current_lo1 = Frontend.frequency;

  // Just return actual frequency without changing anything
  if(first_LO == current_lo1 || first_LO <= 0)
    return first_LO;

  // Direct tuning through local module if available
  if(Verbose > 1)
    fprintf(stderr,"%s retuning front end to %'.3lf\n",chan->name,first_LO);
  if(Frontend.tune != NULL)
    return (*Frontend.tune)(&Frontend,first_LO);

  return first_LO;
}

/* Compute FFT bin shift and time-domain fine tuning offset for specified LO frequency
 N = input fft length
 M = input buffer overlap
 freq = frequency to mix by (double). If negative, shift will be negative
 samprate = input sample rate
 remainder = fine LO frequency (double)

 This version tunes to arbitrary FFT bin rotations and computes the necessary
 block phase correction factor described in equation (12) of
 "Analysis and Design of Efficient and Flexible Fast-Convolution Based Multirate Filter Banks"
 by Renfors, Yli-Kaakinen & Harris, IEEE Trans on Signal Processing, Aug 2014

 Essentially just a modulo function; divide frequency by the width of each bin (eg 40 Hz), returning
 an integer quotient and a double remainder, e.g, +/- 20 Hz
*/
int compute_tuning(int const N, double const samprate,int * const shift,double * const remainder, double const freq){
  assert(!isnan(samprate) && isfinite(samprate) && samprate > 0 && !isnan(freq) && isfinite(freq) && N > 0);
  if(isnan(samprate) || !isfinite(samprate) || samprate <= 0 || isnan(freq) || !isfinite(freq) || N <= 0)
    return -1;
  double const hzperbin = samprate / N;

  // It used to be necessary to round the shift to multiples of V, but I worked out how to
  // step the phase between frames
  //  int const V = N / (M-1);
  //  int const r = V * lrint((freq/hzperbin) / V);
  int const r = (int)lrint(freq/hzperbin);

  if(shift)
    *shift = r;

  if(remainder)
    *remainder = fma(-(double)r, hzperbin, freq);

  // Check if there's no overlap in the range we want
  // Intentionally allow real input to go both ways, for front ends with high and low side injection
  // Even though only one works, this lets us manually check for images
  // No point in tuning to aliases, though
  if(abs(r) >= N/2)
    return -1; // Chan thread will wait for the front end status to change
  return 0;
}

// Run top-of-loop stuff common to all demod types
// 1. If dynamic and sufficiently idle, terminate
// 2. Process any commands from the common command/status channel
// 3. Send any requested delayed status to the common status channel
// 4. Send any status to the output channel
//    if the processed command requires a restart, return +1
// 5. Block until front end is in range
// 6. compute FFT bin shift & fine tuning remainder
// 7. Set fine tuning oscillator frequency & phase
// 8. Run output half (IFFT) of filter
// 9. Update noise estimate
// 10. Run fine tuning, compute average power

// Baseband samples placed in chan->filter.out->output.c
int downconvert(chan_t * const chan){
  assert(chan != NULL);
  if(chan == NULL)
    return -1;

  assert(Blocktime != 0);

  int shift = 0;
  double remainder = 0;

  while(true){
    // Should we die?
    // Will be slower if 0 Hz is outside front end coverage because of slow timed wait below
    // But at least it will eventually go away
    if(chan->lifetime > 0 && --chan->lifetime <= 0){
      // channel timed out
      chan->demod_type = INVALID_DEMOD;  // No demodulator
      if(Verbose > 1)
	fprintf(stderr,"%s timeout\n",chan->name);
      return -1; // terminate needed
    }
    // To save CPU time when the front end is completely tuned away from us, block (with timeout) until the front
    // end status changes rather than process zeroes. We must still poll the terminate flag.
    pthread_mutex_lock(&Frontend.status_mutex);

    // Sign conventions are reversed and simplified from before
    // When RF > LO, tune.second_LO is still negative but shift is now positive
    // When RF < LO, tune.second_LO is still positive but shift is now negative
    double swp = 0;
    if(chan->tune.sweep_rate != 0 && chan->tune.sweep_duration != 0){
      double t = chan->tune.sweep_start + chan->filter.out.next_jobnum * Blocktime; // time at start of block
      t = fmod(t,chan->tune.sweep_period);
      // sweep is active, find frequency at start of block
      if(t < chan->tune.sweep_duration)
	swp = t * chan->tune.sweep_rate;
    }
    chan->tune.second_LO = Frontend.frequency - (chan->tune.freq + swp);
    double freq = -chan->tune.second_LO; // Total logical oscillator frequency
    if(compute_tuning(Frontend.in.ilen + Frontend.in.impulse_length - 1,
		      Frontend.samprate,
		      &shift, &remainder, freq) != 0){
      // No front end coverage of our carrier; wait one block time for it to retune
      chan->sig.bb_power = 0;
      chan->output.power = 0;
      struct timespec timeout; // Needed to avoid deadlock if no front end is available
      clock_gettime(CLOCK_REALTIME,&timeout);
      timeout.tv_nsec += lrint(Blocktime * BILLION); // seconds to nanoseconds
      if(timeout.tv_nsec >= BILLION){
	timeout.tv_sec += 1; // 1 sec in the future
	timeout.tv_nsec -= BILLION;
      }
      pthread_cond_timedwait(&Frontend.status_cond,&Frontend.status_mutex,&timeout);
      pthread_mutex_unlock(&Frontend.status_mutex);
      return 1; // channel idle
    }
    pthread_mutex_unlock(&Frontend.status_mutex);
    unsigned const jobnum = chan->filter.out.next_jobnum;
    execute_filter_output(&chan->filter.out,shift); // block until new data frame
    // Blocks dropped because we fell far behind never get here; count them to keep the oscillator phase below
    int const skipped = (int)(chan->filter.out.next_jobnum - jobnum) - 1;
    float complex * const restrict output = chan->filter.out.output.c;
    if(output == NULL){
      chan->filter.bin_shift = shift; // Needed by spectrum.c in wideband mode
      chan->baseband = NULL;
      return 0; // Probably in spectrum mode, nothing more to do
    }
    int const olen = chan->filter.out.olen;
    // Compute and exponentially smooth noise estimate
    if(isnan(chan->sig.n0) || !isfinite(chan->sig.n0) || chan->sig.n0 <= 0)
      chan->sig.n0 = estimate_noise(chan,shift);
    else {
      chan->sig.n0 += N0_alpha * (estimate_noise(chan,shift) - chan->sig.n0);
    }
    // set fine tuning frequency & phase
    // The fine tuning oscillator runs on the filter's output samples, so its step
    // must use their period, Blocktime / olen. That is not 1/output.samprate in
    // every mode: WFM filters at 256 kHz for its composite but outputs 48 kHz
    // audio, and digital voice filters at 48 kHz but outputs 8 kHz. With
    // 1/output.samprate, WFM's sub-bin correction came out 256/48 = 5.33 times
    // too big, leaving it off by 4.33 times the remainder (up to ~87 Hz with
    // 40 Hz bins). Linear and FM filter at their output rate: unchanged for them.
    double const samptime = Blocktime / olen;
    double const slope = chan->tune.sweep_rate * samptime * samptime; // turns/sample
    uint64_t const sweep_increment = set_nco(-slope);
    uint64_t increment = set_nco(-(remainder * samptime + 0.5 * slope));
    /* Block phase adjustment (folded into the fine tuning osc) in two parts:
       (a) phase_adjust is applied on each block when FFT bin shifts aren't divisible by Overlap; otherwise it's unity
       (b) second term keeps the phase continuous when shift changes
           It is the filter's group delay, (M-1)/2 samples = N/(2*Overlap), expressed in bins: moving the signal
           by d bins changes the filter's linear phase by pi*d/Overlap. It is exact because set_filter() centers
           the impulse response at (M-1)/2; if that centering or the overlap changes, this term must change too.
           (a) needs no extra term for a shift change.
           This holds when the channel is retuned and the input stays put. When the front end is retuned the
           input itself moves, and nothing here keeps the phase continuous across that.
       Be sure to Initialize chan->filter.bin_shift at startup to something bizarre to force this inequality on first call
       See "Analysis and Design of Efficient and Flexible Fast-Convolution Based Multirate Filter Banks" by Renfors, Yli-Kaakinen and harris,
       equation (12).
    */
    if(shift != chan->filter.bin_shift){
      int r = shift % Overlap;
      if (r < 0)
	r += Overlap;
      chan->filter.phase_adjust = (uint64_t)(((__uint128_t)r << 64) / Overlap);
      r = (chan->filter.bin_shift - shift) % (2*Overlap);
      if (r < 0)
	r += 2*Overlap;
      uint64_t const adjustment = (uint64_t)(((__uint128_t)r << 64) / (2*Overlap));
      chan->fine_phase += adjustment;
      chan->filter.bin_shift = shift;
    }
    chan->fine_phase += chan->filter.phase_adjust;
    if(skipped > 0) // advance as if the dropped blocks had been processed (ignores any sweep)
      chan->fine_phase += (uint64_t)skipped * (chan->filter.phase_adjust + olen * increment);
    if(sweep_increment != 0){
      chan->fine_phase = mixdown_chirp(output, olen, chan->fine_phase, increment, sweep_increment);
      increment += olen * sweep_increment;
    } else
      chan->fine_phase = mixdown(output, olen, chan->fine_phase, increment);
    if(chan->filter2.blocking == 0){
      // No secondary filtering, done
      chan->baseband = output;
      chan->sampcount = olen;
    } else {
      // Will trigger execution of input side if buffer is full, returning 1
      if(0 == write_cfilter(&chan->filter2.in, output, olen))
	continue;
      execute_filter_output(&chan->filter2.out, 0); // No frequency shifting, synchronous I/O
      chan->baseband = chan->filter2.out.output.c;
      chan->sampcount = chan->filter2.out.olen;
    }
    if(chan->sampcount != 0)
      chan->sig.bb_power = energy(chan->baseband, chan->sampcount) / chan->sampcount;
    return 0;
  }
  return 0; // Should not actually be reached
}
void response(chan_t * const chan){
  assert(chan != NULL);
  if(chan == NULL)
    return;

  pthread_mutex_lock(&chan->status.lock);
  if(chan->status.output_interval != 0 && chan->status.output_timer == 0 && !chan->output.silent)
    chan->status.output_timer = 1; // channel has become active, send update on this pass
  struct frontend const * const frontend = chan->frontend;
  if(chan->response_needed){
    send_radio_status((struct sockaddr *)&frontend->metadata_dest_socket,frontend,chan); // Send status in response
    chan->status.global_timer = 0; // Just sent one
    // Also send to output stream
    // Only send spectrum on status channel, and only in response to poll
    if(chan->demod_type != SPECT_DEMOD && chan->demod_type != SPECT2_DEMOD){
      send_radio_status((struct sockaddr *)&chan->status.dest_socket,frontend,chan);
      chan->status.output_timer = chan->status.output_interval; // Reload
    }
    chan->response_needed = false;
  } else if(chan->status.global_timer != 0 && --chan->status.global_timer <= 0){
    // Delayed status request, used mainly by all-channel polls to avoid big bursts
    send_radio_status((struct sockaddr *)&frontend->metadata_dest_socket,frontend,chan); // Send status in response
    chan->status.global_timer = 0; // to make sure
  } else if(chan->status.output_interval != 0 && chan->status.output_timer > 0 && --chan->status.output_timer == 0){
    // Output stream status timer has expired; send status on output channel
    send_radio_status((struct sockaddr *)&chan->status.dest_socket,frontend,chan);
    if(!chan->output.silent)
      chan->status.output_timer = chan->status.output_interval; // Restart timer only if channel is active
  }
  pthread_mutex_unlock(&chan->status.lock);
}

// Set main downconverter filter, and filter2 if enabled, to specified channel bandwidth
int set_channel_filter(chan_t * const chan){
  int const samprate = channel_input_samprate(chan);
  // Limit to Nyquist rate, less room for the filter skirt
  // A response still up at the edge of the output band is cut off there by the bin selection alone
  // That edge is far too sharp for the overlap, so the output aliases in time; a filter of +/- Nyquist
  // gives an off-bin tone an error of about -40 dB, worst at the block edges
  // The skirt of a Kaiser windowed sinc reaches its first null sqrt(1 + (beta/pi)^2) / T Hz beyond the edge,
  // where T = Blocktime / (Overlap-1) is the length of the impulse response, the same at any output rate
  float const nyquist = samprate / 2.0f;
  float const bp = chan->filter.kaiser_beta / M_PIf;
  float const skirt = sqrtf(1 + bp * bp) * (float)((Overlap - 1) / Blocktime);
  float limit = max(nyquist - skirt, nyquist / 2); // can't give it all up at very low sample rates
  if(chan->filter.min_IF >= limit || chan->filter.max_IF <= -limit)
    limit = nyquist; // passband lies wholly in the skirt allowance; leave as asked
  float lower = max(chan->filter.min_IF, -limit);
  float upper = min(chan->filter.max_IF, limit);
  assert(lower < upper); // already been checked and optionally swapped a few times
  static _Thread_local bool warned;
  if(Verbose > 0 && !warned && limit < nyquist && (chan->filter.min_IF < -limit || chan->filter.max_IF > limit)){
    warned = true;
    fprintf(stderr,"%s filter IF=[%'.0f,%'.0f] too wide for samprate %'d with kaiser beta %.1f, limited to [%'.0f,%'.0f] (reported once)\n",
	    chan->name, chan->filter.min_IF, chan->filter.max_IF,
	    samprate, chan->filter.kaiser_beta, lower, upper);
  }

  if(Verbose > 1)
    fprintf(stderr,"%s new filter: IF=[%'.0f,%'.0f], samprate %'d, kaiser beta %.1f, filter2 %d\n",
	    chan->name, lower, upper,
	    samprate, chan->filter.kaiser_beta,chan->filter2.blocking);

  bool const old_isb = chan->filter2.out.isb; // Copy old state of ISB flag
  delete_filter_output(&chan->filter2.out);
  delete_filter_input(&chan->filter2.in);
  if(chan->filter2.blocking > 0){
    assert(Blocktime != 0);
    int const blocksize = (int)lrint(chan->filter2.blocking * samprate * Blocktime);
    float const binsize = (float) ((Overlap - 1) / (Blocktime * Overlap));
    float const margin = 4.0f * binsize; // 4 bins should be enough even for large Kaiser betas

    // Use the next power of 2 for FFT efficiency. Zero padding is OK since we're not decimating
    int const n = (int)round2(2 * blocksize); // 2 => Overlap >= 50%
    int const order = n - blocksize;
    if(Verbose > 1)
      fprintf(stderr,"%s filter2 create: L = %d, M = %u, N = %u, isb %d\n", chan->name, blocksize, order+1, n, old_isb);
    // Secondary filter running at 1:1 sample rate with order = filter2.blocking * inblock
    create_filter_input(&chan->filter2.in, blocksize, order+1, COMPLEX, 1); // synchronous, we are writing and reading
    create_filter_output(&chan->filter2.out, &chan->filter2.in, blocksize, COMPLEX);
    chan->filter2.out.isb = old_isb;
    chan->filter2.low = lower;
    chan->filter2.high = upper;
    if(isnan(chan->filter2.kaiser_beta) || chan->filter2.kaiser_beta < 0 || !isfinite(chan->filter2.kaiser_beta))
      chan->filter2.kaiser_beta = chan->filter.kaiser_beta;
    set_filter(&chan->filter2.out,
	       lower/samprate,
	       upper/samprate,
	       chan->filter2.kaiser_beta);
    // Widen the main filter a little to keep its broad skirts from cutting into filter2's response
    // I.e., the main filter becomes a roofing filter
    // Again limit to Nyquist rate with some allowance for rolloff
    lower = max(lower - margin, -limit);
    upper = min(upper + margin, limit);
  }
  // Set main filter
  set_filter(&chan->filter.out,
	     lower/samprate,
	     upper/samprate,
	     chan->filter.kaiser_beta);

  return 0;
}

// scale A/D output power to full scale for monitoring overloads
float scale_ADpower2FS(struct frontend const * const frontend){
  assert(frontend != NULL);
  if(frontend == NULL)
    return NAN;

  assert(frontend->bitspersample > 0);
  // Scale real signals up 3 dB so a rail-to-rail sine will be 0 dBFS, not -3 dBFS
  // Complex signals carry twice as much power, divided between I and Q
  return ldexpf(1.0f, -2*(frontend->bitspersample - 1) + frontend->isreal);
}
// Returns multiplicative factor for converting raw samples to floats with analog gain correction
// Front ends providing floating point in the nominal +/- 1 range have effectively 1 bit/sample, for a unity scale factor
float scale_AD(struct frontend const *frontend){
  assert(frontend != NULL);
  if(frontend == NULL)
    return NAN;

  assert(frontend->bitspersample > 0);
  // net analog gain, dBm to dBFS, that we correct for to maintain unity gain, i.e., 0 dBm -> 0 dBFS

  // These gain values are in dB
  float analog_gain = 0;
  if(!isnan(frontend->rf_gain) && isfinite(frontend->rf_gain))
    analog_gain += frontend->rf_gain;
  if (!isnan(frontend->rf_atten) && isfinite(frontend->rf_atten))
    analog_gain -= frontend->rf_atten;
  if(!isnan(frontend->rf_level_cal) && isfinite(frontend->rf_level_cal))
    analog_gain -= frontend->rf_level_cal; // new sign convention
  if(frontend->isreal)
    analog_gain -= 3.0f;
  // Will first get called before the filter input is created
  //  = (10 ^ (-analog_gain/10)) * 2^(1-bitspersample)
  return ldexpf(dB2voltage(-analog_gain), 1-frontend->bitspersample); // scale to +/-1 by A/D width (float is already scaled)
}
static float get_tone(char const *sname,int i){
  // Any matching PL tones?
  // "tone", "pl" and "ctcss" are synonyms
  char tmp[20];
  if(i == -1)
    snprintf(tmp,sizeof tmp, "tone");
  else
    snprintf(tmp,sizeof tmp, "tone%d",i);
  float tone = config_getfloat(Configtable,sname,tmp,0);

  if(i == -1)
    snprintf(tmp,sizeof tmp, "pl");
  else
    snprintf(tmp,sizeof tmp, "pl%d",i);
  tone = config_getfloat(Configtable,sname,tmp,tone);

  if(i == -1)
    snprintf(tmp,sizeof tmp, "ctcss");
  else
    snprintf(tmp,sizeof tmp, "ctcss%d",i);
  tone = config_getfloat(Configtable,sname,tmp,tone);

  tone = fabsf(tone);
  if(tone > 3000.0f){
    fprintf(stderr,"PL/CTCSS tone %.1f out of range\n",tone);
    tone = 0;
  }
  return tone;
}
static void get_dcs(char const *sname,int i,int *code,bool *inverted){
  char key[20];
  if(i == -1)
    snprintf(key,sizeof key,"dcs");
  else
    snprintf(key,sizeof key,"dcs%d",i);
  char const *cp = config_getstring(Configtable,sname,key,NULL);
  *code = 0;
  *inverted = false;
  if(cp != NULL && !parse_dcs_code(cp,code,inverted)){
    fprintf(stderr,"[%s] Invalid DCS code '%s'; expected a standard code such as 023 or I023\n",
            sname,cp);
    *code = 0;
    *inverted = false;
  }
}
static int fcompare(void const *ap, void const *bp){
  struct ftab const * const a = (struct ftab *)ap;
  struct ftab const * const b = (struct ftab *)bp;
  return (a->f > b->f) ? +1 : (a->f < b->f) ? -1 : 0;
}
static int tcompare(void const *ap,void const *bp){
  double const a = *(double *)ap;

  struct ftab const * const t = (struct ftab *)bp;
  return (a > t->f) ? +1 : (a < t->f) ? -1 : 0;
}

// Handle incoming command queue
// Execute at most one command
// If there are any commands, discard all polls regardless of ordering
// If there are no commands, execute only one poll and discard the rest
// Return true if a restart is needed
bool handle_commands(chan_t *chan){
  response(chan);
  pthread_mutex_lock(&chan->status.lock);

  // Scan the queue, count pending commands (not empty polls)
  int queued_commands = 0;
  for(int i=0;i < CQLEN; i++){
    if(chan->commands[i].buffer != NULL && !is_poll(chan->commands[i].buffer, chan->commands[i].length))
      queued_commands++;
  }
  // Rescan. Execute at most one command, ignore all polls. If no commands, execute only one poll, ignore the rest
  int executed_commands = 0;
  bool restart_needed = false;
  for(int i=0;i < CQLEN; i++){
    if(chan->commands[i].buffer == NULL)
      continue; // empty entry, ignore
    if(is_poll(chan->commands[i].buffer, chan->commands[i].length)){
      if(queued_commands == 0 && !chan->response_needed){ // Only if there are no comands, and this is the first poll
	decode_radio_commands(chan, chan->commands[i].buffer, chan->commands[i].length); // will update and echo the tag
	chan->response_needed = true;
      }
    } else if(executed_commands == 0){
      // Execute at most one command
      restart_needed |= decode_radio_commands(chan, chan->commands[i].buffer, chan->commands[i].length);
      chan->response_needed = true;
      executed_commands++;
    } else
      continue; // else another command, and we've already executed one; leave it on queue
    FREE(chan->commands[i].buffer);
    chan->commands[i].length = 0;
  }
  pthread_mutex_unlock(&chan->status.lock);
  return restart_needed;
}
// A follower's voice lane (voice-channels): its polls are answered, but no
// command is carried out (it isn't a channel of its own: its control
// channel sets it up, and runs it). A command is answered with its status,
// unchanged. Called on the control channel's thread
void handle_lane_polls(chan_t *chan){
  response(chan);
  pthread_mutex_lock(&chan->status.lock);
  for(int i=0;i < CQLEN; i++){
    if(chan->commands[i].buffer == NULL)
      continue;
    if(!chan->response_needed){
      if(is_poll(chan->commands[i].buffer, chan->commands[i].length))
	decode_radio_commands(chan, chan->commands[i].buffer, chan->commands[i].length); // the tag, echoed
      chan->response_needed = true;
    }
    FREE(chan->commands[i].buffer);
    chan->commands[i].length = 0;
  }
  pthread_mutex_unlock(&chan->status.lock);
}

// The control channel no longer follows with lanes (it terminates, or a
// command changed its mode): its lane channels go
void close_follow_lanes(chan_t *chan){
  for(int i = 0; i < chan->p25.nlanes; i++){
    if(Verbose)
      fprintf(stderr,"%s: closing voice lane %s\n",chan->name,chan->p25.lanes[i]->name);
    close_chan(chan->p25.lanes[i]);
    chan->p25.lanes[i] = NULL;
  }
  chan->p25.nlanes = 0;
}

// Round up to a power of two; leave existing powers unchanged.
// Return 0 for input 0 or overflow.
static uint32_t round2(uint32_t v){
  v--;
  v |= v >> 1;
  v |= v >> 2;
  v |= v >> 4;
  v |= v >> 8;
  v |= v >> 16;
  v++;
  return v;
}
// Return a duplicate of the string 'str', ensuring that it's terminated by 'suffix'
static char *ensure_suffix(char const *str, char const *suffix){
  char const *cp = strstr(str,suffix);
  if(cp != NULL && strlen(cp) == strlen(suffix))
    return strdup(str);

  char *result = NULL;
  int len = asprintf(&result,"%s%s",str,suffix);
  if(len < 0)
    return NULL;
  return result;
}
