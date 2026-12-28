using System;
using System.Runtime.InteropServices;
using System.Threading;
using Godot.NativeInterop;

#nullable enable

namespace Godot
{
    internal static class DisposablesTracker
    {
        [UnmanagedCallersOnly]
        internal static void OnGodotShuttingDown()
        {
            try
            {
                OnGodotShuttingDownImpl();
            }
            catch (Exception e)
            {
                ExceptionUtils.LogException(e);
            }
        }

        private static void OnGodotShuttingDownImpl()
        {
            _isShuttingDown = true;

            bool isStdoutVerbose;

            try
            {
                isStdoutVerbose = OS.IsStdOutVerbose();
            }
            catch (ObjectDisposedException)
            {
                // OS singleton already disposed. Maybe OnUnloading was called twice.
                isStdoutVerbose = false;
            }

            if (isStdoutVerbose)
                GD.Print("Unloading: Disposing tracked instances...");

            // Dispose Godot Objects first, and only then dispose other disposables
            // like StringName, NodePath, Godot.Collections.Array/Dictionary, etc.
            // The Godot Object Dispose() method may need any of the later instances.

            GodotObjectInstances.DisposeAll();
            OtherInstances.DisposeAll();

            if (isStdoutVerbose)
                GD.Print("Unloading: Finished disposing tracked instances.");
        }

        private static readonly WeakReferencePool GodotObjectInstances = new();
        private static readonly WeakReferencePool OtherInstances = new();

        private static volatile bool _isShuttingDown;

        /// <summary>
        /// Whether everything that is tracked is being disposed, or was already.
        /// </summary>
        internal static bool IsShuttingDown => _isShuttingDown;

        /// <summary>
        /// Starts tracking an instance. Returns the slot to pass to <see cref="UnregisterGodotObject"/>.
        /// </summary>
        public static int RegisterGodotObject(GodotObject godotObject) => GodotObjectInstances.Add(godotObject);

        /// <summary>
        /// Starts tracking an instance. Returns the slot to pass to <see cref="UnregisterDisposable"/>.
        /// </summary>
        public static int RegisterDisposable(IDisposable disposable) => OtherInstances.Add(disposable);

        /// <summary>
        /// Stops tracking an instance and resets its slot. Does nothing if the instance isn't tracked.
        /// </summary>
        public static void UnregisterGodotObject(ref int slot) => GodotObjectInstances.Remove(ref slot);

        /// <summary>
        /// Stops tracking an instance and resets its slot. Does nothing if the instance isn't tracked.
        /// </summary>
        public static void UnregisterDisposable(ref int slot) => OtherInstances.Remove(ref slot);

        /// <summary>
        /// Weak references to any number of instances. The GC handles are kept and used again for other
        /// instances, because objects like <see cref="StringName"/> are created and disposed all the time,
        /// and allocating a <see cref="WeakReference"/> for each of them costs more than the rest.
        /// Instances can be added and removed from any thread, removing is usually done by the finalizer.
        /// </summary>
        private sealed class WeakReferencePool
        {
            private const int ChunkBits = 10;
            private const int ChunkSize = 1 << ChunkBits;

            private struct Slot
            {
                public GCHandle Handle;
                // The next free slot, or 0 if there is none. Only used while the slot is free.
                public int NextFree;
            }

            // Chunks never move, so the slots can be used while another thread adds a chunk.
            private volatile Slot[][] _chunks = System.Array.Empty<Slot[]>();
            private readonly object _growLock = new();

            // The first free slot (0 if there is none) in the lower half. The upper half changes with each
            // modification, so that a thread notices if the slot was taken and freed again in the meantime.
            private long _freeList;

            // Slots start at 1, so that 0 means that there is no slot.
            private ref Slot GetSlot(int slot) => ref _chunks[(slot - 1) >> ChunkBits][(slot - 1) & (ChunkSize - 1)];

            private static long GetNextFreeList(long freeList, int firstFree)
                => (((freeList >> 32) + 1) << 32) | (uint)firstFree;

            public int Add(object target)
            {
                int index;
                while (true)
                {
                    long freeList = Volatile.Read(ref _freeList);
                    index = (int)freeList;
                    if (index == 0)
                    {
                        index = Grow();
                        break;
                    }

                    int nextFree = Volatile.Read(ref GetSlot(index).NextFree);
                    if (Interlocked.CompareExchange(ref _freeList, GetNextFreeList(freeList, nextFree), freeList) == freeList)
                        break;
                }

                ref Slot slot = ref GetSlot(index);
                if (slot.Handle.IsAllocated)
                    slot.Handle.Target = target;
                else
                    slot.Handle = GCHandle.Alloc(target, GCHandleType.Weak);

                return index;
            }

            public void Remove(ref int slot)
            {
                int index = Interlocked.Exchange(ref slot, 0);
                if (index == 0)
                    return;

                GetSlot(index).Handle.Target = null;
                Free(index, index);
            }

            // Adds slots that are already linked with each other to the free ones.
            private void Free(int first, int last)
            {
                ref Slot lastSlot = ref GetSlot(last);
                while (true)
                {
                    long freeList = Volatile.Read(ref _freeList);
                    Volatile.Write(ref lastSlot.NextFree, (int)freeList);
                    if (Interlocked.CompareExchange(ref _freeList, GetNextFreeList(freeList, first), freeList) == freeList)
                        return;
                }
            }

            // Adds a chunk. Returns its first slot, the others are free.
            private int Grow()
            {
                int first;
                lock (_growLock)
                {
                    Slot[][] chunks = _chunks;
                    first = (chunks.Length << ChunkBits) + 1;

                    var chunk = new Slot[ChunkSize];
                    for (int i = 1; i < ChunkSize - 1; i++)
                        chunk[i].NextFree = first + i + 1;

                    var newChunks = new Slot[chunks.Length + 1][];
                    chunks.CopyTo(newChunks, 0);
                    newChunks[chunks.Length] = chunk;
                    _chunks = newChunks;
                }

                Free(first + 1, first + ChunkSize - 1);
                return first;
            }

            public void DisposeAll()
            {
                foreach (Slot[] chunk in _chunks)
                {
                    foreach (Slot slot in chunk)
                    {
                        if (slot.Handle.IsAllocated && slot.Handle.Target is IDisposable target)
                            target.Dispose();
                    }
                }
            }
        }
    }
}
