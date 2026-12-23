#ifndef _LX_LINUX_ACPI_H_
#define _LX_LINUX_ACPI_H_
#include <linux/types.h>
#include <stddef.h>
typedef void *acpi_handle;
typedef u32 acpi_status;
typedef char *acpi_string;
struct acpi_buffer { size_t length; void *pointer; };
union acpi_object {
	u32 type;
	struct { u32 type; u64 value; } integer;
	struct { u32 type; u32 count; union acpi_object *elements; } package;
};
#define ACPI_TYPE_INTEGER 1
#define ACPI_TYPE_PACKAGE 4
#define ACPI_ALLOCATE_BUFFER ((size_t)-1)
#define ACPI_FAILURE(x) ((x) != 0)
#define ACPI_HANDLE(dev) ((acpi_handle)0)
static inline acpi_status acpi_get_handle(acpi_handle h, acpi_string n, acpi_handle *out)
{ (void)h; (void)n; (void)out; return 5; }
static inline acpi_status acpi_evaluate_object(acpi_handle h, acpi_string n, void *a, struct acpi_buffer *b)
{ (void)h; (void)n; (void)a; (void)b; return 5; }
#endif
