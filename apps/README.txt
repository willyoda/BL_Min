apps/ 下是「联接」到并列工程目录，不是拷贝。
目的：仍打开 BL_min 工作区（会话不丢），侧边栏能看到 / 能编 App。

myled_slow_64K  ->  ..\..\myled_slow_64K
  链接基址 App B: 0x08110000

编译：Terminal -> Run Task -> Build myled_slow_64K
下载/调试：Run and Debug -> myled_slow_64K AppB (GD-Link / OpenOCD)
注意：上电仍从 BL(0x08000000) 起；单独烧 B 不会自动跑，需 BL 跳 B 或调试器进 B。
