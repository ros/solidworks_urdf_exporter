using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using SW2URDF.Utilities;
using Xunit;

namespace SW2URDF.Test
{
    public class TestSelectionSnapshot
    {
        private readonly List<string> components = new List<string> { "previous" };

        [Fact]
        public void ReadsOneBasedIndicesInOrderWithTwoCountQueries()
        {
            const int size = 10000;
            int calls = 0;
            SelectionSnapshot.Read(components, () =>
            {
                calls++;
                return size;
            }, index => index.ToString());

            Assert.Equal(2, calls);
            Assert.Equal(size, components.Count);
            for (int i = 0; i < size; i++)
            {
                Assert.Equal((i + 1).ToString(), components[i]);
            }
        }

        [Fact]
        public void EmptySelectionClearsTheLink()
        {
            SelectionSnapshot.Read(components, () => 0, index => throw new Exception());
            Assert.Empty(components);
        }

        [Fact]
        public void MissingComponentDoesNotSaveAPartialList()
        {
            Assert.Throws<InvalidOperationException>(() =>
                SelectionSnapshot.Read(components, () => 2, index => index == 1 ? "new" : null));
            Assert.Equal("previous", Assert.Single(components));
        }

        [Fact]
        public void FailedReadPreservesComponentsAndPropagatesTheError()
        {
            var failure = new COMException();
            var error = Assert.Throws<COMException>(() =>
                SelectionSnapshot.Read(components, () => 2, index => index == 1 ? "new" : throw failure));
            Assert.Same(failure, error);
            Assert.Equal("previous", Assert.Single(components));
        }

        [Fact]
        public void FailedCountRecheckPreservesComponents()
        {
            int calls = 0;
            Assert.Throws<COMException>(() => SelectionSnapshot.Read(components,
                () => calls++ == 0 ? 1 : throw new COMException(), index => "new"));
            Assert.Equal("previous", Assert.Single(components));
        }

        [Theory]
        [InlineData(2, 1)]
        [InlineData(2, 3)]
        [InlineData(0, 1)]
        [InlineData(-1, -1)]
        public void UnstableOrUnavailableCountPreservesComponents(int initial, int final)
        {
            int calls = 0;
            Assert.Throws<InvalidOperationException>(() =>
                SelectionSnapshot.Read(components, () => calls++ == 0 ? initial : final, index => "new"));
            Assert.Equal("previous", Assert.Single(components));
        }
    }
}
