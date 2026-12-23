#ifndef _LX_LINUX_IOMMU_H_
#define _LX_LINUX_IOMMU_H_
#ifndef IOMMU_READ
#define IOMMU_READ (1 << 0)
#define IOMMU_WRITE (1 << 1)
#endif
#include <linux/device.h>
struct iommu_domain { unsigned int type; };
struct iommu_domain *iommu_paging_domain_alloc(struct device *dev);
int iommu_attach_device(struct iommu_domain *domain, struct device *dev);
void iommu_detach_device(struct iommu_domain *domain, struct device *dev);
int iommu_map(struct iommu_domain *domain, unsigned long iova, phys_addr_t paddr,
    size_t size, int prot, gfp_t gfp);
size_t iommu_unmap(struct iommu_domain *domain, unsigned long iova, size_t size);
void iommu_domain_free(struct iommu_domain *domain);
#endif
