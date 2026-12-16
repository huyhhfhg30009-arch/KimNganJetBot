export interface HotspotSpec {
  id: number;
  code: string;
  name: string;
  locationLabel: string;
  position: [number, number, number];
  cameraPos: [number, number, number];
  cameraTarget: [number, number, number];
  voltage: string;
  protocol: string;
  partKey: string;
  summary: string;
  specs: Array<{ label: string; value: string }>;
  image: string;
}

export interface AssemblyStepInfo {
  step: number;
  title: string;
  subtitle: string;
  fasteners: string;
  description: string;
  checkPoints: string[];
  cameraPos: [number, number, number];
  cameraTarget: [number, number, number];
  image: string;
}

export interface WiringNode {
  id: string;
  title: string;
  subtitle: string;
  voltage: string;
  bus: string;
  color: string;
  x: number; // percentage 0..100
  y: number; // percentage 0..100
  details: string;
}

export interface WiringEdge {
  from: string;
  to: string;
  label: string;
  type: 'power' | 'data' | 'rf';
  protocol: string;
}

export const JETBOT_HOTSPOTS: HotspotSpec[] = [
  {
    id: 1,
    code: 'LIDAR-A1M8',
    name: 'Cảm biến RPLIDAR A1',
    locationLabel: 'Cụm xoay laser trên đỉnh',
    position: [0, 1.5479, 0.05],
    cameraPos: [1.55, 2.05, 1.65],
    cameraTarget: [0, 1.38, 0],
    voltage: '5V DC (Hệ thống quang & Mô-tơ PWM)',
    protocol: 'UART Serial (115200 bps) / OPTMAG',
    partKey: 'rplidarAssy',
    summary:
      'Cảm biến quét laser 2D 360 độ Slamtec RPLIDAR A1M8 truyền động bằng dây đai cao su tròn từ mô-tơ bước lệch tâm phía sau. Thu thập đám mây điểm phục vụ lập bản đồ SLAM (gmapping, Hector, Cartographer) và tự hành tránh vật cản.',
    specs: [
      { label: 'Bán kính quét', value: '0.15m – 12.0m (360° toàn phương)' },
      { label: 'Tần số lấy mẫu', value: '8000 Hz (8000 điểm/giây)' },
      { label: 'Tốc độ quay', value: '5.5 Hz (330 RPM, điều tốc dây đai)' },
      { label: 'Độ phân giải góc', value: '≤ 1°' },
    ],
    image: '/assets/aistudio/1793236899973_8889642223918690408_g3460653462225003312_16bf7651167fdbf1d8da1d81a2d459b9_d0011276.jpg',
  },
  {
    id: 2,
    code: 'JETSON-NANO',
    name: 'NVIDIA Jetson Nano & Quạt PWM',
    locationLabel: 'Bo mạch trung tâm & khối tản nhiệt',
    position: [-0.42, 0.92, 0.0],
    cameraPos: [-1.85, 1.35, 1.35],
    cameraTarget: [0, 0.85, 0],
    voltage: '5V DC – 4A (Qua cầu nối USB / GPIO)',
    protocol: 'MIPI CSI-2, USB 3.0 x4, I2C, UART, Gigabit LAN',
    partKey: 'jetsonNano',
    summary:
      'Bộ não xử lý trung tâm NVIDIA Jetson Nano (Waveshare JETSON-IO-BASE-A) trang bị GPU 128 nhân kiến trúc Maxwell, tản nhiệt nhôm xẻ rãnh màu đen nhám kết hợp quạt làm mát vuông 40mm điều tốc PWM 3 dây.',
    specs: [
      { label: 'GPU / AI Perf', value: '128-core NVIDIA Maxwell / 472 GFLOPS' },
      { label: 'CPU & RAM', value: 'Quad-core ARM Cortex-A57 @ 1.43GHz / 4GB LPDDR4' },
      { label: 'Cổng giao tiếp', value: '4x USB 3.0, RJ45 LAN, HDMI, DP, Micro-USB' },
      { label: 'Hệ điều hành', value: 'Ubuntu 18.04 / ROS Melodic & JetPack SDK' },
    ],
    image: '/assets/aistudio/JETSON-IO-BASE-A-details-7-2_583291d7.jpg',
  },
  {
    id: 3,
    code: 'CSI-IMX219',
    name: 'Camera CSI góc rộng IMX219',
    locationLabel: 'Cụm ống kính & cáp dẹt phía trước',
    position: [0, 0.9361, 1.04225],
    cameraPos: [0.95, 1.15, 2.05],
    cameraTarget: [0, 0.78, 0.75],
    voltage: '3.3V / 1.8V (Cấp trực tiếp qua cáp FFC CSI)',
    protocol: 'MIPI CSI-2 2-Lane (Cáp dẹt AWM 20706 105C 60V VW-1)',
    partKey: 'cameraAssy',
    summary:
      'Mô-đun camera Sony IMX219 8 Megapixel gắn trên giá đỡ kim loại xanh lá có 2 ốc vặn chỉnh góc nghiêng. Kết nối với Jetson Nano bằng dây cáp dẹt FFC màu trắng viền xanh dương.',
    specs: [
      { label: 'Cảm biến', value: 'Sony IMX219 8MP (3280 × 2464 px)' },
      { label: 'Góc nhìn (FOV)', value: '160° Fisheye Góc siêu rộng' },
      { label: 'Tiêu cự & Khẩu độ', value: '3.15mm / F2.35' },
      { label: 'Ứng dụng AI', value: 'OpenCV Tracking, YOLO Object Detection, Road Following' },
    ],
    image: '/assets/aistudio/1793236900331_8889642223918690408_g3460653462225003312_b4ebfed7d508b80c6527feec6264ae05_7ce35d1e.jpg',
  },
  {
    id: 4,
    code: 'WS-EXP-PCB',
    name: 'Bo mạch mở rộng Waveshare',
    locationLabel: 'Mặt bo mạch nguồn & màn hình OLED',
    position: [0, 0.62, -0.68],
    cameraPos: [0.85, 1.05, -2.15],
    cameraTarget: [0, 0.58, -0.35],
    voltage: 'Input 12.6V DC → Output 5V/5A Buck Regulator',
    protocol: 'I2C (OLED + INA219), USB Audio, UART/CAN MCU điều khiển',
    partKey: 'wavesharePcb',
    summary:
      'Bo mạch mở rộng đa năng Waveshare tích hợp vi điều khiển phụ điều khiển động cơ PID, mạch sạc bảo vệ pin 3S, màn hình OLED 0.91" hiển thị IP/Pin, công tắc nguồn ON/OFF, chip âm thanh kép + 2 micro MEMS và chiết áp âm lượng.',
    specs: [
      { label: 'Màn hình phụ', value: 'OLED 0.91 inch (128×32 px) xanh trắng' },
      { label: 'Giám sát nguồn', value: 'IC INA219 đo điện áp, dòng điện & công suất thực' },
      { label: 'Âm thanh AI', value: '2 Loa trầm bên dưới + 2 Micro silicone MEMS chống ồn' },
      { label: 'Điều khiển', value: 'MCU STM32 băm xung PWM + đọc Encoder 2 kênh' },
    ],
    image: '/assets/aistudio/1793236900562_8889642223918690408_g3460653462225003312_4481533e5e588fb81f8fce59f0a2ea60_dcc98b92.jpg',
  },
  {
    id: 5,
    code: 'BAT-18650-3S',
    name: 'Khay pin 18650',
    locationLabel: 'Khay chứa pin kẹp giữa gầm',
    position: [0, 0.44, -0.38],
    cameraPos: [-1.45, 0.68, -1.75],
    cameraTarget: [0, 0.42, -0.15],
    voltage: '11.1V Danh định / 12.6V Sạc đầy (3S Li-ion)',
    protocol: 'Power Rail 12.6V DC + Mạch bảo vệ BMS quá dòng/quá xả',
    partKey: 'battery',
    summary:
      'Hộp chứa 3 viên pin sạc Li-ion 18650 vỏ xanh dương mắc nối tiếp (3S), đặt gọn giữa tấm khung gầm xanh lá và bo mạch mở rộng Waveshare thông qua hệ thống trụ đồng lục giác.',
    specs: [
      { label: 'Cấu hình cell', value: '3 × Pin Li-ion 18650 (3.7V / 2600–3400mAh)' },
      { label: 'Điện áp hoạt động', value: '9.6V (Cạn) – 11.1V (Chuẩn) – 12.6V (Đầy)' },
      { label: 'Sạc trực tiếp', value: 'Giắc DC 12.6V/2A hỗ trợ vừa sạc vừa chạy' },
      { label: 'Bảo vệ an toàn', value: 'Chống ngắn mạch, quá dòng, cân bằng cell 3S' },
    ],
    image: '/assets/aistudio/1793236900840_8889642223918690408_g3460653462225003312_c978137fe5e63f53707d94c651c59767_b22acd79.jpg',
  },
  {
    id: 6,
    code: 'DRV-MOTOR-WHEEL',
    name: 'Động cơ DC & Bánh xe mâm xanh',
    locationLabel: 'Cụm truyền động hai bên',
    position: [1.06625, 0.33, 0],
    cameraPos: [2.15, 0.55, 0.65],
    cameraTarget: [0.45, 0.32, 0],
    voltage: '12V DC (Điều khiển cầu H TB6612 / PWM)',
    protocol: 'Cáp 6 chân (M+, M-, GND, VCC 3.3V, Pha A, Pha B Encoder)',
    partKey: 'wheels',
    summary:
      'Cặp động cơ giảm tốc DC vỏ kim loại bạc tích hợp bộ mã hóa vòng quay (Hall AB Quadrature Encoder) gắn dưới gầm qua gá chữ L xanh lá. Nối qua khớp đồng lục giác ra mâm xe 10 chấu kép (5 cặp chấu) sơn xanh dương ánh kim bóng và lốp cao su vân gai địa hình.',
    specs: [
      { label: 'Động cơ', value: 'DC Gearmotor 12V 37GB-520 (Tỷ số truyền 1:30)' },
      { label: 'Tốc độ không tải', value: '330 RPM (Mô-men xoắn cao)' },
      { label: 'Encoder phản hồi', value: 'Hall 11 PPR × 30 = 330 xung/vòng (AB Phase)' },
      { label: 'Bánh xe', value: 'Đường kính 65mm, mâm 10 chấu xanh ánh kim #0066CC' },
    ],
    image: '/assets/aistudio/1793236915715_8889642223918690408_g3460653462225003312_ed6e0dc9f5533caddeda288edf0bb1e4_c475fa19.jpg',
  },
  {
    id: 7,
    code: 'CASTER-DUAL',
    name: 'Bánh xe đa hướng kép',
    locationLabel: 'Bánh lăn đa hướng trước và sau',
    position: [0, 0.16, 0.72],
    cameraPos: [1.35, 0.28, 1.65],
    cameraTarget: [0, 0.2, 0.45],
    voltage: 'Cơ khí thuần túy (Ổ bi xoay 360°)',
    protocol: 'Cân bằng 4 điểm tiếp đất (2 Bánh chính + 2 Bánh đa hướng)',
    partKey: 'casters',
    summary:
      'Hai cụm bánh xe đa hướng (Swivel Caster Wheels) gắn đối xứng ở mũi và đuôi mặt dưới tấm gầm xanh lá bằng đế thép mạ crom 4 ốc và trụ đồng ngắn, giúp JetBot giữ thăng bằng hoàn hảo khi tăng/giảm tốc và xoay tại chỗ 360 độ.',
    specs: [
      { label: 'Vật liệu khung', value: 'Thép dập mạ Crom sáng bóng, ổ bi xoay 360°' },
      { label: 'Bánh lăn', value: 'Cao su xám đậm chống trượt, giảm chấn êm ái' },
      { label: 'Cách lắp ghép', value: 'Đệm 4 trụ đồng ngắn M3 giúp đồng phẳng với bánh chính' },
      { label: 'Chức năng', value: 'Chống bốc đầu/chúi mũi khi phanh gấp hoặc leo dốc nhẹ' },
    ],
    image: '/assets/aistudio/1793236900629_8889642223918690408_g3460653462225003312_4d87668be23f12ba77d7dd9287a9e920_76f4e137.jpg',
  },
  {
    id: 8,
    code: 'WIFI-DUAL-SMA',
    name: 'Hệ thống ăng-ten Wi-Fi kép',
    locationLabel: 'Cặp ăng-ten thuôn dài phía đuôi',
    position: [0.68, 1.05, -0.74],
    cameraPos: [1.75, 1.35, -1.85],
    cameraTarget: [0, 0.9, -0.55],
    voltage: 'RF Passive 50Ω (Card M.2 Intel AC8265 3.3V)',
    protocol: 'IEEE 802.11ac Dual-Band (2.4GHz / 5GHz) + Bluetooth 4.2',
    partKey: 'antennas',
    summary:
      'Hai ăng-ten Wi-Fi thuôn dài màu đen nhám bắt vào 2 đầu nối SMA mạ vàng ở hai góc đuôi tấm gầm xanh lá. Nối với card mạng không dây AC8265 bên dưới Jetson Nano qua 2 sợi cáp đồng trục đen mảnh vòng từ dưới gầm lên.',
    specs: [
      { label: 'Băng tần hỗ trợ', value: '2.4GHz (300Mbps) & 5GHz (867Mbps) MIMO 2x2' },
      { label: 'Độ lợi ăng-ten', value: '5 dBi Omni-directional (Xoay gập 90°)' },
      { label: 'Chuẩn đầu nối', value: 'RP-SMA Mạ vàng + Cáp IPEX/U.FL đồng trục' },
      { label: 'Ứng dụng ROS', value: 'Truyền luồng video FPV & bản đồ RViz độ trễ thấp' },
    ],
    image: '/assets/aistudio/1793236900075_8889642223918690408_g3460653462225003312_daf07cc06a2640c8773faec56cb78a53_56def5aa.jpg',
  },
];

export const ASSEMBLY_STEPS: AssemblyStepInfo[] = [
  {
    step: 1,
    title: 'Bước 1: Lắp Động cơ DC, Bánh đa hướng & Đầu nối SMA dưới gầm',
    subtitle: 'Cụm truyền động gầm & luồn cáp Encoder qua khe giữa',
    fasteners: '8× Ốc M3×6mm, 8× Trụ đồng ngắn, 2× Gá động cơ chữ L xanh lá, 2× Tán SMA mạ vàng',
    description:
      'Cố định 2 động cơ giảm tốc DC vỏ bạc vào mặt dưới tấm gầm xanh lá thông qua cặp gá chữ L. Bắt 2 cụm bánh xe đa hướng (caster wheels) ở mũi và đuôi xe qua trụ đồng ngắn. Gắn 2 đầu nối SMA mạ vàng ở hai góc đuôi gầm và luồn 2 dây cáp encoder 6 chân bọc gen đen qua 2 khe chữ nhật ở giữa gầm lên tầng trên.',
    checkPoints: [
      'Đuôi mạch encoder màu đen quay vào nhau ở tâm gầm',
      'Dây cáp encoder luồn gọn qua 2 lỗ khoét chữ nhật chính giữa',
      '2 bánh đa hướng xoay 360 độ tự do không cọ vào vỏ động cơ',
    ],
    cameraPos: [1.85, 0.35, 1.85],
    cameraTarget: [0, 0.25, 0],
    image: '/assets/aistudio/1793236900394_8889642223918690408_g3460653462225003312_294a585e4622eb53a165d0dd3369b352_6569300b.jpg',
  },
  {
    step: 2,
    title: 'Bước 2: Lắp cặp Bánh xe lốp gai mâm xanh dương',
    subtitle: 'Khớp nối lục giác bằng đồng & ốc khóa tâm trục',
    fasteners: '2× Khớp nối lục giác đồng, 2× Ốc chí M3 khóa trục D, 2× Ốc bạc M4 bắt tâm mâm',
    description:
      'Lồng khớp nối lục giác bằng đồng vào trục vát chữ D của 2 động cơ giảm tốc và siết chặt ốc chí. Lắp cặp bánh xe lốp cao su gai địa hình với mâm 10 chấu kép (5 cặp chấu) màu xanh dương ánh kim vào khớp lục giác và siết cố định bằng ốc bạc ở tâm trục.',
    checkPoints: [
      'Vân gai lốp cao su hướng đều về phía trước theo chiều tiến',
      'Khớp nối đồng ăn khớp hoàn toàn vào hốc lục giác mặt trong mâm xanh',
      'Ốc bạc tâm trục siết vừa tay giúp bánh quay đồng tâm không đảo',
    ],
    cameraPos: [2.25, 0.65, 1.15],
    cameraTarget: [0, 0.33, 0],
    image: '/assets/aistudio/1793236915715_8889642223918690408_g3460653462225003312_ed6e0dc9f5533caddeda288edf0bb1e4_c475fa19.jpg',
  },
  {
    step: 3,
    title: 'Bước 3: Lắp Trụ đồng, Khay pin 18650 & Bo mạch Waveshare',
    subtitle: 'Tầng nguồn 12.6V, màn hình OLED & âm thanh kép',
    fasteners: '4× Trụ đồng lục giác M3×30mm, 8× Ốc M3, 3× Pin sạc 18650 vỏ xanh dương',
    description:
      'Bắt 4 trụ đồng lục giác lên mặt trên tấm gầm xanh lá, đặt hộp chứa 3 viên pin 18650 màu xanh dương vào giữa rồi đặt bo mạch mở rộng Waveshare PCB màu đen lên trên. Cắm 2 giắc dây động cơ 6 chân từ dưới gầm lên và vòng 2 dây cáp đồng trục ăng-ten màu đen lên chờ sẵn.',
    checkPoints: [
      'Lắp đúng cực (+)/(-) của 3 viên pin 18650 theo ký hiệu trong khay',
      'Cụm công tắc ON/OFF, màn hình OLED 0.91" và giắc sạc 12.6V quay về phía đuôi xe',
      'Bánh xe chiết áp/loa tròn màu đen nằm gọn kẹp giữa 2 tầng mạch',
    ],
    cameraPos: [-1.85, 1.05, -1.65],
    cameraTarget: [0, 0.55, -0.15],
    image: '/assets/aistudio/1793236900840_8889642223918690408_g3460653462225003312_c978137fe5e63f53707d94c651c59767_b22acd79.jpg',
  },
  {
    step: 4,
    title: 'Bước 4: Đặt NVIDIA Jetson Nano, Tản nhiệt, Quạt & Cầu nối USB chữ U',
    subtitle: 'Tầng xử lý trung tâm AI & kết nối dữ liệu tầng dưới',
    fasteners: '4× Trụ đồng lục giác M3×40mm, 1× Cầu nối USB chữ U Waveshare, 4× Ốc bắt quạt PWM',
    description:
      'Bắt tiếp 4 trụ đồng cao lên mặt bo mạch mở rộng, cố định bo mạch NVIDIA Jetson Nano kèm khối tản nhiệt nhôm đen và quạt PWM vuông ở giữa. Cắm cầu nối chữ U màu đen có logo Waveshare vào cổng USB 3.0 của Jetson Nano và cổng Micro-USB của mạch Waveshare bên hông trái.',
    checkPoints: [
      'Cụm cổng USB 3.0 xanh dương, LAN RJ45 và HDMI/DP quay về bên hông trái',
      'Dây quạt 3 màu (Đỏ, Vàng, Đen) vòng gọn qua cạnh bên vào chân FAN PWM',
      'Cầu nối USB chữ U cắm sát khít hai tầng bo mạch',
    ],
    cameraPos: [-2.05, 1.35, 0.95],
    cameraTarget: [0, 0.85, 0],
    image: '/assets/aistudio/1793236900721_8889642223918690408_g3460653462225003312_5568d0ccd7f30cc2fbd5d67ab7a463b5_d5c92a30.jpg',
  },
  {
    step: 5,
    title: 'Bước 5: Lắp Giá đỡ xanh lá, Camera CSI IMX219 & Cáp dẹt AWM 20706',
    subtitle: 'Hệ thống thị giác máy tính góc rộng 160° phía trước',
    fasteners: '2× Ốc M3 bắt chân giá đỡ, 2× Ốc vặn chỉnh góc cổ camera, 4× Ốc M2 cố định PCB camera',
    description:
      'Bắt giá đỡ kim loại uốn cong màu xanh lá vào mũi tấm gầm. Gắn cụm camera góc rộng IMX219 lên phần cổ gật gù bằng 2 ốc vặn bên hông. Uốn cong mềm mại dây cáp dẹt màu trắng viền xanh dương (AWM 20706 105C 60V VW-1) từ đỉnh camera cắm thẳng vào khe CSI phía trước khối tản nhiệt Jetson Nano.',
    checkPoints: [
      'Mặt lá đồng của cáp dẹt FFC hướng đúng chiều vào phía khối tản nhiệt',
      'Khóa lẫy nhựa đen của khe cắm CSI được ấn chặt cố định cáp',
      'Góc nghiêng camera chỉnh hướng thẳng về phía trước (~10°)',
    ],
    cameraPos: [1.25, 1.25, 2.05],
    cameraTarget: [0, 0.82, 0.65],
    image: '/assets/aistudio/1793236900277_8889642223918690408_g3460653462225003312_960b64f5f17e40a68550e4b1929f5770_0d36f7df.jpg',
  },
  {
    step: 6,
    title: 'Bước 6: Lắp Tầng đế đen & Cụm cảm biến Laser RPLIDAR A1',
    subtitle: 'Tầng cảm biến SLAM 360° & cơ cấu truyền động dây đai',
    fasteners: '4× Trụ lục giác màu đen, 1× Tấm đế đen chữ U, 8× Ốc M3 đầu dù',
    description:
      'Đặt tấm đế màu đen che phía trên quạt Jetson Nano và cố định lên 4 trụ đồng. Bắt 4 trụ lục giác màu đen nâng đỡ cụm RPLIDAR A1 ở tầng trên cùng (đầu quét tròn đen hướng về trước, mô-tơ bước vỏ bạc và puly kéo dây đai cao su nằm phía sau). Cắm cáp tín hiệu nhiều màu của Lidar xuống cổng A1 trên bo mạch.',
    checkPoints: [
      'Dây đai cao su tròn căng đều quanh rãnh puly đen và thân RPLIDAR',
      'Cửa sổ quang học chứa thấu kính laser không bị dây cáp che khuất',
      'Giắc 6 chân của RPLIDAR cắm đúng chiều vào chân A1 trên mạch mở rộng',
    ],
    cameraPos: [1.65, 1.85, 1.65],
    cameraTarget: [0, 1.32, 0],
    image: '/assets/aistudio/1793236899794_8889642223918690408_g3460653462225003312_cc585515e117871d8bc4a018f138415d_b185bff4.jpg',
  },
  {
    step: 7,
    title: 'Bước 7: Vặn 2 Ăng-ten Wi-Fi, Gạt nguồn ON & Kiểm tra OLED',
    subtitle: 'Hoàn thiện lắp ráp & khởi động hệ thống ROS AI',
    fasteners: '2× Ăng-ten Wi-Fi thuôn dài màu đen nhám (Chuẩn RP-SMA)',
    description:
      'Vặn chặt 2 ăng-ten Wi-Fi màu đen nhám dựng đứng song song vào 2 đầu nối SMA mạ vàng ở đuôi xe. Gạt công tắc nguồn phía sau sang vị trí ON: đèn LED báo sáng, quạt PWM và đầu quét RPLIDAR bắt đầu quay, màn hình OLED 0.91" sáng xanh trắng hiển thị địa chỉ IP, điện áp pin 12.6V và trạng thái ROS sẵn sàng.',
    checkPoints: [
      '2 ăng-ten dựng đứng song song ở hai góc đuôi không chạm vào bánh xe',
      'Màn hình OLED hiển thị rõ địa chỉ IP Wi-Fi và mức pin ~12.6V',
      'Đầu quét RPLIDAR A1 quay êm đều ở tốc độ ~5.5 vòng/giây',
    ],
    cameraPos: [1.95, 1.55, -1.95],
    cameraTarget: [0, 0.9, 0],
    image: '/assets/aistudio/1793236900075_8889642223918690408_g3460653462225003312_daf07cc06a2640c8773faec56cb78a53_56def5aa.jpg',
  },
];

export const WIRING_NODES: WiringNode[] = [
  {
    id: 'battery',
    title: 'Khay Pin 3S 18650',
    subtitle: '3× Cell Li-ion 3.7V mắc nối tiếp',
    voltage: '11.1V – 12.6V DC',
    bus: 'Main Power Rail + BMS',
    color: '#f59e0b',
    x: 15,
    y: 82,
    details: 'Cung cấp nguồn chính 12.6V (khi sạc đầy) cho toàn bộ hệ thống và mạch cầu H động cơ. Hỗ trợ sạc trực tiếp qua giắc DC 12.6V/2A.',
  },
  {
    id: 'waveshare',
    title: 'Bo mạch Mở rộng Waveshare',
    subtitle: 'STM32 MCU · Buck 5V/5A · INA219 · Audio',
    voltage: '12.6V In → 5V/5A & 3.3V Out',
    bus: 'I2C / UART / USB Bridge',
    color: '#76B900',
    x: 50,
    y: 80,
    details: 'Trạm trung chuyển nguồn & điều khiển thời gian thực: hạ áp 5V/5A nuôi Jetson Nano, đọc dòng/áp qua INA219, xuất màn hình OLED 0.91" và băm xung PID cho 2 động cơ.',
  },
  {
    id: 'motors',
    title: '2× Động cơ DC & Encoder',
    subtitle: '37GB-520 12V 330RPM · Hall AB',
    voltage: '12V PWM + 3.3V Hall Sensor',
    bus: '2× Cáp 6 chân (M+, M-, VCC, GND, A, B)',
    color: '#76B900',
    x: 85,
    y: 80,
    details: 'Nhận xung PWM 12V từ cầu H trên mạch Waveshare và gửi xung phản hồi tốc độ/hướng quay Encoder 2 kênh A/B về MCU STM32 để tính toán Odometry.',
  },
  {
    id: 'jetson',
    title: 'NVIDIA Jetson Nano 4GB',
    subtitle: '128-Core Maxwell GPU · ARM A57',
    voltage: '5.0V DC / 4A',
    bus: 'USB 3.0 / MIPI CSI-2 / I2C / GPIO 40-pin',
    color: '#76B900',
    x: 50,
    y: 22,
    details: 'Xử lý trung tâm các thuật toán ROS SLAM (gmapping/Cartographer), mạng nơ-ron sâu TensorRT, OpenCV và giao tiếp không dây qua card Intel AC8265.',
  },
  {
    id: 'camera',
    title: 'Camera CSI IMX219 8MP',
    subtitle: 'Ống kính góc rộng 160° Fisheye',
    voltage: '3.3V / 1.8V (CSI Bus)',
    bus: 'Cáp dẹt FFC AWM 20706 (MIPI CSI-2)',
    color: '#76B900',
    x: 15,
    y: 18,
    details: 'Truyền luồng hình ảnh thô tốc độ cao trực tiếp vào bộ xử lý ISP của Jetson Nano với độ trễ gần bằng 0 thông qua cáp dẹt 15 chân.',
  },
  {
    id: 'rplidar',
    title: 'Cảm biến Laser RPLIDAR A1',
    subtitle: 'Quét 360° 12m @ 8000Hz (Dây đai)',
    voltage: '5.0V DC (Logic & Motor)',
    bus: 'UART Serial 115200 bps (A1 Port)',
    color: '#76B900',
    x: 85,
    y: 22,
    details: 'Quét tia laser hồng ngoại 360 độ xung quanh robot, gửi tọa độ góc (θ) và khoảng cách (d) về node /scan của ROS để xây dựng bản đồ 2D.',
  },
  {
    id: 'gamepad',
    title: 'Tay cầm Không dây & Wi-Fi',
    subtitle: 'USB Dongle 2.4GHz · 2× Ăng-ten 5dBi',
    voltage: '5V USB / RF 2.4GHz & 5GHz',
    bus: 'USB HID / IEEE 802.11ac',
    color: '#38bdf8',
    x: 15,
    y: 50,
    details: 'Nhận lệnh điều khiển từ tay cầm không dây Waveshare (nút A/B/X/Y, 2 cần Analog) và truyền dữ liệu Telemetry/RViz qua 2 ăng-ten SMA.',
  },
];

export const WIRING_EDGES: WiringEdge[] = [
  {
    from: 'battery',
    to: 'waveshare',
    label: '12.6V DC Power + BMS',
    type: 'power',
    protocol: 'DC Rail 12.6V / 5A',
  },
  {
    from: 'waveshare',
    to: 'motors',
    label: 'PWM 12V + Encoder A/B',
    type: 'data',
    protocol: 'Dual 6-Pin JST (PID Closed-Loop)',
  },
  {
    from: 'waveshare',
    to: 'jetson',
    label: '5V Power + Cầu nối USB chữ U',
    type: 'power',
    protocol: 'GPIO 5V + USB 3.0 / I2C / Serial',
  },
  {
    from: 'camera',
    to: 'jetson',
    label: 'Cáp dẹt AWM 20706',
    type: 'data',
    protocol: 'MIPI CSI-2 2-Lane (1080p/30fps)',
  },
  {
    from: 'rplidar',
    to: 'waveshare',
    label: 'Cáp 6 màu Lidar (A1 Port)',
    type: 'data',
    protocol: 'UART 115200 bps + 5V Motor PWM',
  },
  {
    from: 'gamepad',
    to: 'jetson',
    label: 'RF 2.4GHz / Wi-Fi 5GHz MIMO',
    type: 'rf',
    protocol: 'USB Dongle + 2× RP-SMA Coax',
  },
];

export const REAL_PHOTO_GALLERY = [
  {
    title: 'Góc nhìn Studio 3/4 Trước - Trái',
    caption: 'Tổng thể NVIDIA JetBot ROS AI Kit với khung xanh lá, mâm xanh dương và RPLIDAR A1.',
    src: '/assets/aistudio/61H5_CUdilL._AC_UF1000_1000_QL80__43a561bc.jpg',
  },
  {
    title: 'Sơ đồ Cấu tạo & Chú thích Linh kiện',
    caption: 'Các bộ phận chính: WiFi kép, RPLIDAR A1, Quạt PWM, Camera góc rộng, Loa kép, OLED 0.91" và Động cơ Encoder.',
    src: '/assets/aistudio/JetBot-ROS-AI-Kit-details-33_2d648155-f71f-4f2c-8ee5-1252d2debdf7_9f55d202.webp',
  },
  {
    title: 'Bản vẽ Kích thước Kỹ thuật (mm)',
    caption: 'Đường kính khung gầm 213.25mm, chiều cao đỉnh Lidar 154.79mm, chiều cao ăng-ten 164.91mm.',
    src: '/assets/aistudio/JetBot-ROS-AI-Kit-details-size_610bfcbe.webp',
  },
  {
    title: 'Mặt dưới Gầm & Hệ truyền động',
    caption: '2 động cơ DC vỏ bạc, mạch encoder đen, 2 khe luồn dây, 2 bánh đa hướng mạ crom và 2 chân SMA.',
    src: '/assets/aistudio/1793236900394_8889642223918690408_g3460653462225003312_294a585e4622eb53a165d0dd3369b352_6569300b.jpg',
  },
  {
    title: 'Cận cảnh Cụm cổng Jetson Nano & Cầu nối chữ U',
    caption: 'Giắc DC, HDMI/DP, 4 cổng USB 3.0 xanh dương, cầu nối chữ U Waveshare, cổng LAN RJ45 và bánh xe âm lượng.',
    src: '/assets/aistudio/1793236900721_8889642223918690408_g3460653462225003312_5568d0ccd7f30cc2fbd5d67ab7a463b5_d5c92a30.jpg',
  },
  {
    title: 'Mặt sau: Công tắc ON/OFF, OLED & GPIO 40-pin',
    caption: 'Công tắc nguồn, màn hình OLED 0.91", giắc sạc 12.6V, nút RESET/BOOT và 2 ăng-ten Wi-Fi.',
    src: '/assets/aistudio/1793236900562_8889642223918690408_g3460653462225003312_4481533e5e588fb81f8fce59f0a2ea60_dcc98b92.jpg',
  },
  {
    title: 'Cụm RPLIDAR A1 & Truyền động Dây đai',
    caption: 'Đầu quét laser tròn đen khắc chữ RPLIDAR, mô-tơ bước vỏ bạc lệch tâm và puly kéo dây đai cao su.',
    src: '/assets/aistudio/1793236899794_8889642223918690408_g3460653462225003312_cc585515e117871d8bc4a018f138415d_b185bff4.jpg',
  },
  {
    title: 'Tay cầm Không dây Waveshare 2.4GHz',
    caption: 'Vỏ đen nhám, 2 cần analog cổ xanh dương, D-pad, 4 nút A/B/X/Y và các phím SELECT, START, HOME.',
    src: '/assets/aistudio/1793236911682_8889642223918690408_g3460653462225003312_1f37be766aff42f37d1a9d2bc32544a5_c9a57f7a.jpg',
  },
];
