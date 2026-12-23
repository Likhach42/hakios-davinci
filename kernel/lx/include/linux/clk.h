#ifndef _LX_LINUX_CLK_H_
#define _LX_LINUX_CLK_H_
#include <linux/device.h>
struct clk;
struct clk_bulk_data { const char *id; struct clk *clk; };
int devm_clk_bulk_get_optional(struct device *dev, int num, struct clk_bulk_data *clks);
int clk_bulk_prepare_enable(int num, struct clk_bulk_data *clks);
void clk_bulk_disable_unprepare(int num, struct clk_bulk_data *clks);
struct clk *devm_clk_get(struct device *dev, const char *id);
unsigned long clk_get_rate(struct clk *clk);
#endif
