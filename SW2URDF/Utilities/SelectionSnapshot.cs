using System;
using System.Collections.Generic;

namespace SW2URDF.Utilities
{
    internal static class SelectionSnapshot
    {
        // SOLIDWORKS uses one-based indices. Never destroy the last good list
        // if COM fails or the selection count changes during the read.
        internal static void Read<T>(List<T> destination, Func<int> count, Func<int, T> read)
            where T : class
        {
            int size = count();
            if (size < 0)
            {
                throw new InvalidOperationException("Selection count unavailable.");
            }

            var next = new List<T>(size);
            for (int index = 1; index <= size; index++)
            {
                T value = read(index);
                if (value == null)
                {
                    throw new InvalidOperationException("Cannot read component " + index +
                        " of " + size + ". Resolve the component and reselect it.");
                }
                next.Add(value);
            }
            if (count() != size)
            {
                throw new InvalidOperationException("Selection changed during capture. Please retry.");
            }

            // Preserve the list instance held by the link.
            if (destination.Capacity < size)
            {
                destination.Capacity = size;
            }
            destination.Clear();
            destination.AddRange(next);
        }
    }
}
