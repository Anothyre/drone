import { useEffect, useState } from 'react';
import { start } from './core/engine';
import { Horizon, ThrottleTape } from './ui/Hud';
import { Sticks } from './ui/Sticks';
import { Rail } from './ui/Rail';
import { TopBar } from './ui/TopBar';
import { PacketStrip } from './ui/PacketStrip';
import { Alerts, Legend, Settings } from './ui/Overlays';

export default function App() {
  const [settings, setSettings] = useState(false);
  useEffect(() => start(), []);

  return (
    <div className="grid-bg flex min-h-dvh select-none flex-col bg-bg font-din text-fg xl:h-dvh xl:overflow-hidden">
      <TopBar settings={settings} onSettings={() => setSettings((v) => !v)} />
      <main className="grid min-h-0 flex-1 xl:grid-rows-[minmax(0,1fr)] grid-cols-[104px_1fr] gap-px bg-line xl:grid-cols-[136px_1fr_320px]">
        <ThrottleTape />
        <Horizon />
        <Sticks />
      </main>
      <Rail />
      <PacketStrip />
      <Settings open={settings} />
      <Legend />
      <Alerts />
    </div>
  );
}
