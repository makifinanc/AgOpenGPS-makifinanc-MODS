using System.Diagnostics;
using System.IO;
using System.Media;

namespace AgOpenGPS
{
    public class CSound
    {
        //sound objects - wave files in resources
        public readonly PrioritySoundPlayer sndBoundaryAlarm = new PrioritySoundPlayer(Properties.Resources.Alarm10);
        public readonly PrioritySoundPlayer sndUTurnTooClose = new PrioritySoundPlayer(Properties.Resources.TF012);

        public readonly PrioritySoundPlayer sndAutoSteerOn = new PrioritySoundPlayer(Properties.Resources.SteerOn, true);
        public readonly PrioritySoundPlayer sndAutoSteerOff = new PrioritySoundPlayer(Properties.Resources.SteerOff, true);
        public readonly PrioritySoundPlayer sndHydLiftUp = new PrioritySoundPlayer(Properties.Resources.HydUp);
        public readonly PrioritySoundPlayer sndHydLiftDn = new PrioritySoundPlayer(Properties.Resources.HydDown);
        public readonly PrioritySoundPlayer sndRTKAlarm = new PrioritySoundPlayer(Properties.Resources.rtk_lost);
        public readonly PrioritySoundPlayer sndSectionOn = new PrioritySoundPlayer(Properties.Resources.SectionOn);
        public readonly PrioritySoundPlayer sndSectionOff = new PrioritySoundPlayer(Properties.Resources.SectionOff);
        public readonly PrioritySoundPlayer sndHeadland = new PrioritySoundPlayer(Properties.Resources.Headland);
        public readonly PrioritySoundPlayer sndRTKRecoverd = new PrioritySoundPlayer(Properties.Resources.rtk_back);

        public bool isBoundAlarming, isRTKAlarming;
        public bool RTKWasAlarming = false;

        public bool isSteerSoundOn, isTurnSoundOn, isHydLiftSoundOn, isSectionsSoundOn;

        public bool isHydLiftChange;

        public CSound()
        {
            isSteerSoundOn = Properties.Settings.Default.setSound_isAutoSteerOn;
            isHydLiftSoundOn = Properties.Settings.Default.setSound_isHydLiftOn;
            isTurnSoundOn = Properties.Settings.Default.setSound_isUturnOn;
            isSectionsSoundOn = Properties.Settings.Default.setSound_isSectionsOn;
        }
    }

    public class PrioritySoundPlayer
    {
        private static readonly Stopwatch clock = Stopwatch.StartNew();
        private static long priorityUntilMs = 0;
        private const long PriorityWindowMs = 1000;

        private readonly SoundPlayer player;
        private readonly bool isPriority;

        public PrioritySoundPlayer(Stream stream, bool isPriority = false)
        {
            this.player = new SoundPlayer(stream);
            this.isPriority = isPriority;
        }

        public void Play()
        {
            long now = clock.ElapsedMilliseconds;
            if (isPriority)
            {
                priorityUntilMs = now + PriorityWindowMs;
                player.Play();
            }
            else if (now >= priorityUntilMs)
            {
                player.Play();
            }
        }

        public void PlayLooping()
        {
            long now = clock.ElapsedMilliseconds;
            if (isPriority)
            {
                priorityUntilMs = now + PriorityWindowMs;
                player.PlayLooping();
            }
            else if (now >= priorityUntilMs)
            {
                player.PlayLooping();
            }
        }

        public void PlaySync()
        {
            long now = clock.ElapsedMilliseconds;
            if (isPriority)
            {
                priorityUntilMs = now + PriorityWindowMs;
                player.PlaySync();
            }
            else if (now >= priorityUntilMs)
            {
                player.PlaySync();
            }
        }

        public void Stop() => player.Stop();
        public void Load() => player.Load();
        public void Dispose() => player.Dispose();

        public static implicit operator SoundPlayer(PrioritySoundPlayer p) => p?.player;
    }
}