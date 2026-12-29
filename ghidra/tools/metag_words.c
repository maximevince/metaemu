/* Disassemble META words with the binutils printer in xtask/metag-dis.c.
   Reads "PC WORD" pairs in hex, writes "PC WORD PREFIX|NAME|OPERANDS".
   Build: cc -w -I DIR_WITH_EMPTY_HEADERS -o metag_words metag_words.c
   tools/check.sh creates the header stubs. */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

typedef unsigned char bfd_byte;
typedef unsigned long bfd_vma;
typedef int bfd_boolean;
#define TRUE 1
#define FALSE 0
#define ATTRIBUTE_UNUSED __attribute__ ((unused))

typedef struct disassemble_info
{
  int (*fprintf_func) (void *, const char *, ...);
  void *stream;
  int (*read_memory_func) (bfd_vma, bfd_byte *, unsigned int,
			   struct disassemble_info *);
  void (*print_address_func) (bfd_vma, struct disassemble_info *);
  int bytes_per_chunk;
} disassemble_info;

static unsigned int
bfd_getl32 (const bfd_byte *p)
{
  return p[0] | p[1] << 8 | p[2] << 16 | (unsigned int) p[3] << 24;
}

#include "../../xtask/metag.h"
#include "../../xtask/metag-dis.c"

static char line[512];
static unsigned int current;

static int
append (void *stream, const char *format, ...)
{
  va_list args;
  size_t used = strlen (line);

  va_start (args, format);
  vsnprintf (line + used, sizeof line - used, format, args);
  va_end (args);
  return 0;
}

static int
read_word (bfd_vma address, bfd_byte *out, unsigned int size,
	   disassemble_info *info)
{
  unsigned int i;
  for (i = 0; i < size; i++)
    out[i] = current >> (8 * i);
  return 0;
}

static void
print_address (bfd_vma address, disassemble_info *info)
{
  append (NULL, "0x%08x", (unsigned int) address);
}

int
main (void)
{
  disassemble_info info = { append, NULL, read_word, print_address, 4 };
  unsigned int pc;

  while (scanf ("%x %x", &pc, &current) == 2)
    {
      line[0] = 0;
      print_insn_metag (pc, &info);
      printf ("%08x %08x %s\n", pc, current, line[0] ? line : "?");
    }
  return 0;
}
