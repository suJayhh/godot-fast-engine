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
            Variants.DisposeAll();
            Arrays.DisposeAll();
            Dictionaries.DisposeAll();
            NodePaths.DisposeAll();
            StringNames.DisposeAll();

            if (isStdoutVerbose)
                GD.Print("Unloading: Finished disposing tracked instances.");
        }

        // These have a finalizer.
        private static readonly InstancePool<IntPtr> GodotObjectInstances = new(GCHandleType.Weak, null);

        // These don't have a finalizer, see `AfterCollection`. Their values can be used until the instance doesn't exist
        // anymore, also by the finalizers of other objects that have a reference to it.
        internal static readonly InstancePool<godot_variant.movable> Variants =
            new(GCHandleType.WeakTrackResurrection, static (ref godot_variant.movable value) => value.DangerousSelfRef.Dispose());
        internal static readonly InstancePool<godot_array.movable> Arrays =
            new(GCHandleType.WeakTrackResurrection, static (ref godot_array.movable value) => value.DangerousSelfRef.Dispose());
        internal static readonly InstancePool<godot_dictionary.movable> Dictionaries =
            new(GCHandleType.WeakTrackResurrection, static (ref godot_dictionary.movable value) => value.DangerousSelfRef.Dispose());
        internal static readonly InstancePool<godot_node_path.movable> NodePaths =
            new(GCHandleType.WeakTrackResurrection, static (ref godot_node_path.movable value) => value.DangerousSelfRef.Dispose());
        internal static readonly InstancePool<godot_string_name.movable> StringNames =
            new(GCHandleType.WeakTrackResurrection, static (ref godot_string_name.movable value) => value.DangerousSelfRef.Dispose());

        private static volatile bool _isShuttingDown;

        static DisposablesTracker()
        {
            _ = new AfterCollection();
        }

        /// <summary>
        /// Whether everything that is tracked is being disposed, or was already.
        /// </summary>
        internal static bool IsShuttingDown => _isShuttingDown;

        /// <summary>
        /// Starts tracking an instance. Returns the slot to pass to <see cref="UnregisterGodotObject"/>.
        /// </summary>
        public static int RegisterGodotObject(GodotObject godotObject) => GodotObjectInstances.Add(godotObject, default);

        /// <summary>
        /// Stops tracking an instance and resets its slot. Does nothing if the instance isn't tracked.
        /// </summary>
        public static void UnregisterGodotObject(GodotObject godotObject, ref int slot) => GodotObjectInstances.Remove(godotObject, ref slot);

        /// <summary>
        /// Frees the native values of collected instances after each garbage collection, because nothing has a reference
        /// to this and so its finalizer is called every time. The instances would need finalizers themselves otherwise.
        /// Objects with a finalizer are slower to create, and have to be kept and moved once more before they are
        /// collected. Games create lots of short-lived values, so this made the pauses for garbage collections longer.
        /// </summary>
        private sealed class AfterCollection
        {
            ~AfterCollection()
            {
                if (_isShuttingDown)
                    return;

                // Created first, so that a collection which happens in the meantime isn't missed.
                _ = new AfterCollection();

                try
                {
                    Variants.FreeCollected();
                    Arrays.FreeCollected();
                    Dictionaries.FreeCollected();
                    NodePaths.FreeCollected();
                    StringNames.FreeCollected();
                }
                catch (Exception e)
                {
                    ExceptionUtils.LogException(e);
                }
            }
        }

        internal delegate void FreeValue<T>(ref T value);

        /// <summary>
        /// Weak references to any number of instances, with the native value of each of them. The GC handles are kept and
        /// used again for other instances, because objects like <see cref="StringName"/> are created and disposed all the
        /// time, and allocating a <see cref="WeakReference"/> for each of them costs more than the rest.
        /// Instances can be added and removed from any thread.
        /// </summary>
        internal sealed class InstancePool<T> where T : unmanaged
        {
            private const int ChunkBits = 10;
            private const int ChunkSize = 1 << ChunkBits;

            private struct Slot
            {
                public GCHandle Handle;
                public T Value;
                // Odd while the slot is used. It changes each time the slot is taken or freed. Whoever makes it
                // even again owns the value.
                public int State;
                // The next free slot, or 0 if there is none. Only used while the slot is free.
                public int NextFree;
            }

            private sealed class Chunk
            {
                public readonly Slot[] Slots = new Slot[ChunkSize];
                // Is 0 if no slot is used, to skip the chunk when freeing the values of collected instances.
                public int HasUsedSlots;
            }

            private readonly GCHandleType _handleType;
            private readonly FreeValue<T>? _freeValue;

            // Chunks never move, so the slots can be used while another thread adds a chunk.
            private volatile Chunk[] _chunks = System.Array.Empty<Chunk>();
            private readonly object _growLock = new();

            // The first free slot (0 if there is none) in the lower half. The upper half changes with each
            // modification, so that a thread notices if the slot was taken and freed again in the meantime.
            private long _freeList;

            /// <param name="handleType">The type of weak reference.</param>
            /// <param name="freeValue">Frees the value of an instance that was collected. This is
            /// <see langword="null"/> if the instances have a finalizer that does it.</param>
            public InstancePool(GCHandleType handleType, FreeValue<T>? freeValue)
            {
                _handleType = handleType;
                _freeValue = freeValue;
            }

            private static bool IsUsed(int state) => (state & 1) != 0;

            // Slots start at 1, so that 0 means that there is no slot.
            private ref Slot GetSlot(int slot) => ref _chunks[(slot - 1) >> ChunkBits].Slots[(slot - 1) & (ChunkSize - 1)];

            private static long GetNextFreeList(long freeList, int firstFree)
                => (((freeList >> 32) + 1) << 32) | (uint)firstFree;

            /// <summary>
            /// Starts tracking an instance. Returns its slot.
            /// </summary>
            public int Add(object target, T value)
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

                Chunk chunk = _chunks[(index - 1) >> ChunkBits];
                ref Slot slot = ref chunk.Slots[(index - 1) & (ChunkSize - 1)];
                if (slot.Handle.IsAllocated)
                    slot.Handle.Target = target;
                else
                    slot.Handle = GCHandle.Alloc(target, _handleType);

                slot.Value = value;
                // From here on the value is freed if the instance doesn't exist anymore.
                Volatile.Write(ref slot.State, slot.State + 1);
                Volatile.Write(ref chunk.HasUsedSlots, 1);
                GC.KeepAlive(target);

                return index;
            }

            /// <summary>
            /// Stops tracking an instance and resets its slot. The value isn't freed, that's up to the caller.
            /// Does nothing if the instance isn't tracked.
            /// </summary>
            public void Remove(object target, ref int slot)
            {
                int index = Interlocked.Exchange(ref slot, 0);
                if (index == 0)
                    return;

                ref Slot usedSlot = ref GetSlot(index);
                // Has to change before the target, for the instance not to be mistaken for a collected one.
                Interlocked.Increment(ref usedSlot.State);
                usedSlot.Handle.Target = null;
                GC.KeepAlive(target);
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
                    Chunk[] chunks = _chunks;
                    first = (chunks.Length << ChunkBits) + 1;

                    var chunk = new Chunk();
                    for (int i = 1; i < ChunkSize - 1; i++)
                        chunk.Slots[i].NextFree = first + i + 1;

                    var newChunks = new Chunk[chunks.Length + 1];
                    chunks.CopyTo(newChunks, 0);
                    newChunks[chunks.Length] = chunk;
                    _chunks = newChunks;
                }

                Free(first + 1, first + ChunkSize - 1);
                return first;
            }

            // Frees the value if the instance of the slot was collected. The slot has to be added to the free ones then.
            private bool TryFreeCollected(ref Slot slot, int state)
            {
                if (slot.Handle.Target != null)
                    return false;

                // The slot may have been freed since then, and may even be used by another instance already.
                if (Interlocked.CompareExchange(ref slot.State, state + 1, state) != state)
                    return false;

                T value = slot.Value;
                _freeValue!(ref value);
                return true;
            }

            /// <summary>
            /// Frees the values of the instances that don't exist anymore.
            /// </summary>
            public void FreeCollected()
            {
                Chunk[] chunks = _chunks;
                for (int i = 0; i < chunks.Length; i++)
                {
                    Chunk chunk = chunks[i];
                    // It's reset before looking at the slots, and set after a slot is taken, so none can be missed.
                    if (Interlocked.Exchange(ref chunk.HasUsedSlots, 0) == 0)
                        continue;

                    Slot[] slots = chunk.Slots;
                    bool hasUsedSlots = false;
                    int first = 0;
                    int last = 0;
                    for (int j = 0; j < slots.Length; j++)
                    {
                        if (_isShuttingDown)
                            return;

                        ref Slot slot = ref slots[j];
                        int state = Volatile.Read(ref slot.State);
                        if (!IsUsed(state))
                            continue;

                        if (!TryFreeCollected(ref slot, state))
                        {
                            hasUsedSlots = true;
                            continue;
                        }

                        int index = (i << ChunkBits) + j + 1;
                        if (first == 0)
                            first = index;
                        else
                            Volatile.Write(ref GetSlot(last).NextFree, index);
                        last = index;
                    }

                    if (hasUsedSlots)
                        Volatile.Write(ref chunk.HasUsedSlots, 1);

                    if (first != 0)
                        Free(first, last);
                }
            }

            public void DisposeAll()
            {
                foreach (Chunk chunk in _chunks)
                {
                    for (int i = 0; i < chunk.Slots.Length; i++)
                    {
                        ref Slot slot = ref chunk.Slots[i];
                        int state = Volatile.Read(ref slot.State);
                        if (!IsUsed(state))
                            continue;

                        if (slot.Handle.Target is IDisposable target)
                            target.Dispose();
                        else if (_freeValue != null)
                            TryFreeCollected(ref slot, state);
                    }
                }
            }
        }
    }
}
